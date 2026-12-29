// Single-use B3 adapter. Reuse the passive B2 transport/feedback, never link B2 motion exports.
#ifdef B2_MOTION
#error B3 requires the passive B2 transport
#endif
#include "b2_servol_win.cpp"
#include <cstdio>

namespace {
Frame anchor;
constexpr double age_limit=.350, heartbeat_limit=1., at_mm=.35, at_deg=.15;
bool settled(const Frame& f){return f.speed<=1. && f.joint_speed<=.5;}
std::atomic<bool> moving{false};
std::atomic<double> pulse{0};
double next_motion_check=0; // protected by lock_cmd, per dispatched move
int next_slot=0;
bool attempted=false;
double startup_deadline=0;
bool stage(const char* name){
    if(now()>=startup_deadline || fault || lost){
        fault=true;
        return false;
    }
    std::fprintf(stderr,"B33 startup: %s\n",name);
    std::fflush(stderr);
    return true;
}
Pose target{};
bool explicit_flag(){
    int n=0; auto args=CommandLineToArgvW(GetCommandLineW(),&n);
    if(!args) return false;
    bool ok=false;
    for(int i=1;i<n;i++) if(!wcscmp(args[i],L"--allow-motion")) ok=true;
    LocalFree(args);
    return ok;
}
double angle(const Pose& a,const Pose& b){
    auto u=quaternion(a),v=quaternion(b); double dot=0;
    for(int i=0;i<4;i++) dot+=u[i]*v[i];
    return 360/3.141592653589793*acos(std::min(1.,std::abs(dot)));
}
bool close_to(const Pose& a,const Pose& b,double mm,double deg){
    double sum=0;
    for(int i=0;i<3;i++) sum+=(a[i]-b[i])*(a[i]-b[i]);
    return sum<=mm*mm && angle(a,b)<=deg;
}
int boundary(const Frame& f){
    if(f.seq<3 || now()-f.host>age_limit) return 1;
    if(f.speed>15) return 2;
    if(f.joint_speed>14.32) return 3;
    if(!close_to(f.tcp,f.flange,.1,.05)) return 4;
    if(std::abs(f.tcp[2]-anchor.tcp[2])>3.) return 5;
    if(angle(f.tcp,anchor.tcp)>8.) return 6;
    if(std::abs(std::abs(f.tcp[4])-180)>3.) return 7;
    for(int i=0;i<2;i++) if(std::abs(f.tcp[i]-anchor.tcp[i])>10.) return 8;
    for(int i=0;i<6;i++) if(std::abs(f.joints[i]-anchor.joints[i])>20.) return 9;
    return 0;
}
bool corridor(const Frame& f){return boundary(f)==0;}
std::atomic<int> first_failure{0};
std::array<double,7> failure_info{};
std::atomic<bool> failure_info_ready{false};
bool reject(int code){
    int unset=0;
    if(first_failure.compare_exchange_strong(unset,code)){
        auto f=snapshot();
        failure_info={double(state.load()),double(safety.load()),f.speed,f.joint_speed,
                      1000*(now()-f.host),1000*(now()-pulse.load()),f.seq};
        failure_info_ready=true;
    }
    fault=true;
    return false;
}
bool autonomous_safe(){
    const int s=safety.load();
    return s==SAFETY_STATE_SW_SOS || s==SAFETY_STATE_SW_RUN ||
           s==SAFETY_STATE_CW_SOS || s==SAFETY_STATE_CW_RUN;
}
bool good(){
    if(!opened || closing || lost) return reject(10);
    if(!owned || !grant()) return reject(11);
    if(!autonomous_safe()) return reject(12);
    if(!allowed()) return reject(13);
    if(fault) return reject(14);
    int code=boundary(snapshot());
    return code==0 || reject(code);
}
bool still(){
    auto f=snapshot();
    return state==STATE_STANDBY && corridor(f) && settled(f);
}
// Called only between completed slots. A stationary SOS is never a move permit.
bool prepare_move(const Pose& previous){
    auto at_rest=[&](){
        return good() && still() && close_to(snapshot().tcp,previous,at_mm,at_deg);
    };
    if(!at_rest()) return false;
    const int s=safety.load();
    if(s==SAFETY_STATE_SW_SOS || s==SAFETY_STATE_CW_SOS){
        std::fprintf(stderr,"B33 step: stationary safety=%d, requesting EVENT_MOVE\n",s);
        std::fflush(stderr);
        const double deadline=now()+3.;
        if(!at_rest() || !robot->set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE))
            return false;
        while(!ready()){
            if(now()>=deadline || !at_rest()) return false;
            Sleep(5);
        }
        if(now()>=deadline) return false;
    }
    return at_rest() && ready();
}
bool idle(int s,int mode){
    if(s==STATE_SAFE_OFF) return mode==SAFETY_STATE_JH_SOS || mode==SAFETY_STATE_VD_STO;
    return s==STATE_STANDBY && (mode==SAFETY_STATE_JH_SOS || mode==SAFETY_STATE_SW_SOS ||
        mode==SAFETY_STATE_CW_SOS || mode==SAFETY_STATE_SW_RUN || mode==SAFETY_STATE_CW_RUN);
}
bool parked_now(bool settling=false){
    auto f=snapshot();
    if(fault || lost || !opened || closing || now()>=startup_deadline || !corridor(f)) return false;
    if(settling){
        double sq=0;
        for(int i=0;i<3;i++) sq+=std::pow(f.tcp[i]-anchor.tcp[i],2);
        return sq<1. && angle(f.tcp,anchor.tcp)<.5;
    }
    return settled(f) && close_to(f.tcp,anchor.tcp,at_mm,at_deg);
}
bool stable_idle(int s){
    auto first=snapshot();
    while(now()-first.host<.55 || snapshot().seq<first.seq+4){
        if(!parked_now() || !grant() || state!=s || !idle(s,safety)) return false;
        Sleep(5);
    }
    return parked_now() && grant() && state==s && idle(s,safety);
}
bool startup_error(const char* why){
    auto f=snapshot();
    std::fprintf(stderr,"B33 startup: %s state=%d safety=%d grant=%d fault=%d lost=%d "
        "age_ms=%.2f speed=%.4f joint=%.4f angle=%.4f boundary=%d\n",
        why,state.load(),safety.load(),int(grant()),int(fault.load()),int(lost.load()),
        1000*(now()-f.host),f.speed,f.joint_speed,angle(f.tcp,anchor.tcp),boundary(f));
    std::fflush(stderr);
    return false;
}
bool await_standby(){
    const double limit=std::min(now()+15,startup_deadline);
    double since=0;
    bool seen_standby=false;
    while(now()<limit){
        if(!grant() || lost || fault || !parked_now(true))
            return startup_error("handover guard");
        auto f=snapshot();
        int s=state.load();
        if(s==STATE_STANDBY) seen_standby=true;
        else if(s!=STATE_SAFE_OFF || seen_standby) return startup_error("unexpected state");
        if(s!=STATE_STANDBY || !idle(s,safety)){
            since=0;
        }else if(!since){
            since=now();
        }else if(f.host-since>=.5 && grant() && parked_now() &&
                 state==STATE_STANDBY && idle(STATE_STANDBY,safety)){
            return true;
        }
        Sleep(5);
    }
    return startup_error("standby timeout");
}
bool take_over(int initial,int initial_safety){
    if(!idle(initial,initial_safety) || !parked_now() || grant()) return false;
    handover=true;
    if(!stage("force request") || state!=initial || safety!=initial_safety || !parked_now() ||
       !robot->manage_access_control(MANAGE_ACCESS_CONTROL_FORCE_REQUEST)) return false;
    if(!stage("wait for grant")) return false;
    const double until=std::min(now()+15,startup_deadline);
    while(!grant()){
        if(now()>=until || !parked_now() || state!=initial || !idle(initial,safety) ||
           access==MONITORING_ACCESS_CONTROL_DENY) return false;
        Sleep(5);
    }
    if(!stage("verify grant and stationary feedback") || !stable_idle(initial)) return false;
    if(initial==STATE_SAFE_OFF){
        // Only the originally displayed, operator-confirmed normal off state is eligible.
        if(!stage("recheck normal off") || safety!=initial_safety || !stable_idle(STATE_SAFE_OFF) ||
           !stage("servo on once") || !grant() || !parked_now() || state!=STATE_SAFE_OFF ||
           safety!=initial_safety || !robot->set_robot_control(CONTROL_SERVO_ON)) return false;
        if(!stage("wait for standby")) return false;
        return await_standby();
    }
    return stable_idle(STATE_STANDBY);
}
int cancel() noexcept {
    fault=true;
    if(!moving && !(opened && (owned || handover) && state==STATE_MOVING)) return 0;
    if(lost) return 1; // Disconnected: no host command can be delivered.
    try {
        bool authority=grant();
        if(!robot->stop(STOP_TYPE_QUICK) || !authority) return 2;
        moving=false;
        return 0;
    }catch(...){return 3;}
}
void supervise(){
    while(!closing){
        if(!good() || (moving && now()-pulse.load()>heartbeat_limit)){
            reject(15);
            std::lock_guard<std::mutex> guard(lock_cmd);
            cancel();
            return;
        }
        Sleep(3);
    }
}
Pose goal(int slot,Pose p){
    if(p[3]<=-180.) p[3]+=360.;
    if(slot==0 || slot==14 || slot==27) return p;
    int index=slot-(slot<14?1:2), row=index/5,col=index%5;
    constexpr double yaw[5][5]={{5,-5,-2.5,0,2.5},{0,2.5,5,-5,-2.5},
        {-5,-2.5,0,2.5,5},{2.5,5,-5,-2.5,0},{-2.5,0,2.5,5,-5}};
    p[0]+=3*(col-2); p[1]+=3*(2-row); p[3]+=yaw[row][col];
    if(p[3]>180.) p[3]-=360.;
    if(p[3]<=-180.) p[3]+=360.;
    return p;
}
}

API grid_preview(int slot,double* xyz){
    if(!xyz || slot<0 || slot>27) return 1;
    auto p=goal(slot,Pose{});
    xyz[0]=p[0];xyz[1]=p[1];xyz[2]=p[3];
    return 0;
}

API grid_arm(const double* expected,int initial,int initial_safety) try {
    if(!expected || !explicit_flag() || attempted || !opened || fault || lost ||
       !idle(initial,initial_safety) || state!=initial || safety!=initial_safety) return 1;
    attempted=true;
    startup_deadline=now()+40;
    if(!stage("validate measured anchor")) return 1;
    anchor=snapshot();
    Pose reference{};
    for(int i=0;i<6;i++){
        if(!std::isfinite(expected[i])) return 2;
        reference[i]=expected[i];
    }
    if(!close_to(anchor.tcp,reference,at_mm,at_deg) || !parked_now() ||
       std::abs(anchor.tcp[2]-380)>2 || std::abs(anchor.tcp[3])>180 ||
       std::abs(anchor.joints[4])<30) return 2;
    if(!take_over(initial,initial_safety)){startup_error("takeover refused");return 3;}
    owned=true;
    handover=false;
    if(!stage("set autonomous mode") || !grant() || !still() || !parked_now() ||
       !robot->set_robot_mode(ROBOT_MODE_AUTONOMOUS) ||
       !stage("verify mode") || robot->get_robot_mode()!=ROBOT_MODE_AUTONOMOUS ||
       !grant() || fault || lost || !still() ||
       !stage("set safety mode") ||
       !robot->set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE) ||
       !stage("verify ready")) return 6;
    double until=now()+3;
    while(!ready() && now()<until && grant() && parked_now()) Sleep(10);
    if(!stage("verify stationary") || !ready() || !good() || !still() || !parked_now()) return 7;
    watcher=std::thread(supervise);
    return 0;
}catch(...){fault=true;return 8;}

// No arbitrary target API. Only a fixed sequence of absolute, unblended moves is accepted.
API grid_step(int slot) try {
    std::lock_guard<std::mutex> guard(lock_cmd);
    if(!watcher.joinable() || slot!=next_slot || slot<0 || slot>27 || moving ||
       !good() || !still()) return 1;
    if(slot==0 && (!stage("C0 check motion") || robot->check_motion()!=0 ||
       !stage("C0 verify origin") || !good() || !still())) return 2;
    if(slot && !close_to(snapshot().tcp,target,at_mm,at_deg)) return 2;
    const Pose next=goal(slot,anchor.tcp);
    if(close_to(snapshot().tcp,next,at_mm,at_deg)){target=next;next_slot++;return 0;}
    if(slot==0){fault=true;return 2;}
    if(!prepare_move(target)){reject(12);return 6;}
    target=next;
    float dest[6],vel[2]={5.f,2.f},acc[2]={10.f,4.f};
    for(int i=0;i<6;i++) dest[i]=float(target[i]);
    if(!good() || !still() || !ready()){fault=true;return 3;}
    next_motion_check=0;
    pulse=now(); moving=true;
    if(!robot->amovel(dest,vel,acc,0.f,MOVE_MODE_ABSOLUTE,MOVE_REFERENCE_BASE)){
        cancel();return 4;
    }
    next_slot++;return 0;
}catch(...){cancel();return 5;}

API grid_poll() try {
    std::unique_lock<std::mutex> guard(lock_cmd);
    if(!watcher.joinable()) return -1;
    if(!good()){cancel();return -1;}
    if(moving && now()-pulse.load()>heartbeat_limit){reject(15);cancel();return -2;}
    pulse=now();
    auto f=snapshot();
    if(state!=STATE_STANDBY || !settled(f) || !close_to(f.tcp,target,at_mm,at_deg)) return 1;
    if(!moving) return 0;
    if(now()<next_motion_check) return 1;
    // The polling thread can see a stationary sample before the controller is idle.
    // Let the watchdog acquire lock_cmd even if the SDK blocks.
    guard.unlock();
    int status=robot->check_motion();
    guard.lock();
    if(status<0 || !good() || now()-pulse.load()>heartbeat_limit){
        reject(16);cancel();return -4;
    }
    const double returned=now();
    pulse=returned;
    next_motion_check=returned+.100;
    // INIT (1) and BUSY (2) are pending. Never infer completion from an
    // undocumented positive status either; the step deadline remains active.
    if(status>0) return 1;
    if(!still() || !close_to(snapshot().tcp,target,at_mm,at_deg)) return 1;
    moving=false; return 0;
}catch(...){cancel();return -3;}

API grid_abort(){
    std::lock_guard<std::mutex> guard(lock_cmd);
    return cancel();
}

API grid_fault_code(){return first_failure.load();}
API grid_fault_info(double* out){
    if(!out || !failure_info_ready) return 1;
    std::copy(failure_info.begin(),failure_info.end(),out);
    return 0;
}

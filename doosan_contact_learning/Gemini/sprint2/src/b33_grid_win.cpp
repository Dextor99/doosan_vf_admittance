// Single-use B3 adapter. Reuse the passive B2 transport/feedback, never link B2 motion exports.
#ifdef B2_MOTION
#error B3 requires the passive B2 transport
#endif
#include "b2_servol_win.cpp"
#include <cstdio>

namespace {
Frame anchor;
std::atomic<bool> moving{false};
std::atomic<double> pulse{0};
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
bool corridor(const Frame& f){
    if(f.seq<3 || now()-f.host>.150 || f.speed>15 || f.joint_speed>14.32 ||
       !close_to(f.tcp,f.flange,.1,.05) || std::abs(f.tcp[2]-380)>1 ||
       std::abs(f.tcp[2]-anchor.tcp[2])>.5 || angle(f.tcp,anchor.tcp)>5.5 ||
       std::abs(std::abs(f.tcp[4])-180)>2) return false;
    for(int i=0;i<2;i++) if(std::abs(f.tcp[i]-anchor.tcp[i])>6.6) return false;
    for(int i=0;i<6;i++) if(std::abs(f.joints[i]-anchor.joints[i])>10) return false;
    return true;
}
bool good(){
    return opened && !closing && !lost && !fault && owned && grant() && ready()
        && allowed() && corridor(snapshot());
}
bool still(){
    auto f=snapshot();
    return state==STATE_STANDBY && corridor(f) && f.speed<=.15 && f.joint_speed<=.1;
}
int cancel() noexcept {
    fault=true;
    if(!moving) return 0;
    if(!grant() || lost) return 1;
    try {
        if(!robot->stop(STOP_TYPE_QUICK)) return 2;
        moving=false;
        return 0;
    }catch(...){return 3;}
}
void supervise(){
    while(!closing){
        if(!good() || (moving && now()-pulse.load()>.2)){
            fault=true;
            std::lock_guard<std::mutex> guard(lock_cmd);
            cancel();
            return;
        }
        Sleep(3);
    }
}
Pose goal(int slot,Pose p){
    if(slot==0 || slot==14 || slot==27) return p;
    int index=slot-(slot<14?1:2), row=index/5,col=index%5;
    constexpr double yaw[5][5]={{5,-5,-2.5,0,2.5},{0,2.5,5,-5,-2.5},
        {-5,-2.5,0,2.5,5},{2.5,5,-5,-2.5,0},{-2.5,0,2.5,5,-5}};
    p[0]+=3*(col-2); p[1]+=3*(2-row); p[3]+=yaw[row][col];
    return p;
}
}

API grid_preview(int slot,double* xyz){
    if(!xyz || slot<0 || slot>27) return 1;
    auto p=goal(slot,Pose{});
    xyz[0]=p[0];xyz[1]=p[1];xyz[2]=p[3];
    return 0;
}

API grid_arm(const double* expected) try {
    if(!expected || !explicit_flag() || attempted || !opened || fault || lost ||
       state!=STATE_STANDBY || safety!=SAFETY_STATE_JH_SOS) return 1;
    attempted=true;
    startup_deadline=now()+20;
    if(!stage("read mode") || robot->get_robot_mode()!=ROBOT_MODE_MANUAL ||
       !stage("check motion") || robot->check_motion()!=0 || !stage("validate anchor")) return 1;
    anchor=snapshot();
    Pose reference{};
    for(int i=0;i<6;i++){
        if(!std::isfinite(expected[i])) return 2;
        reference[i]=expected[i];
    }
    if(!close_to(anchor.flange,reference,.3,.15) || !still() ||
       std::abs(anchor.tcp[2]-380)>.5 || std::abs(std::abs(anchor.tcp[4])-180)>1 ||
       std::abs(anchor.joints[4])<30 || std::abs(anchor.tcp[3])>174) return 2;
    if(!stage("normal access request") || !still() ||
       (!grant() && !robot->manage_access_control(MANAGE_ACCESS_CONTROL_REQUEST))) return 3;
    if(!stage("wait for grant")) return 4;
    double until=std::min(now()+15,startup_deadline);
    while(!grant() && now()<until && !lost && !fault && still()){
        if(access==MONITORING_ACCESS_CONTROL_DENY) return 4;
        Sleep(10);
    }
    if(!grant() || lost || fault || !still() || !close_to(snapshot().tcp,anchor.tcp,.2,.1)) return 5;
    owned=true;
    if(!stage("set autonomous mode") || !robot->set_robot_mode(ROBOT_MODE_AUTONOMOUS) ||
       !stage("verify mode") || robot->get_robot_mode()!=ROBOT_MODE_AUTONOMOUS ||
       !grant() || fault || lost || !still() ||
       !stage("set safety mode") ||
       !robot->set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE) ||
       !stage("verify ready")) return 6;
    until=now()+3;
    while(!ready() && now()<until && !fault && !lost) Sleep(10);
    if(!stage("verify stationary") || !good() || !still()) return 7;
    watcher=std::thread(supervise);
    return 0;
}catch(...){fault=true;return 8;}

// No arbitrary target API. Only a fixed sequence of absolute, unblended moves is accepted.
API grid_step(int slot) try {
    std::lock_guard<std::mutex> guard(lock_cmd);
    if(slot==0 && (!watcher.joinable() || !stage("C0 check motion"))) return 1;
    double step_deadline=now()+1.;
    if(!watcher.joinable() || slot!=next_slot || slot<0 || slot>27 || moving ||
       !good() || !still() || robot->check_motion()!=0 || !good()) return 1;
    if(now()>=step_deadline || (slot==0 && !stage("C0 verify origin"))){fault=true;return 2;}
    if(slot && !close_to(snapshot().tcp,target,.25,.1)) return 2;
    target=goal(slot,anchor.tcp);
    if(close_to(snapshot().tcp,target,.15,.06)){next_slot++;return 0;}
    if(slot==0){fault=true;return 2;}
    float dest[6],vel[2]={5.f,2.f},acc[2]={10.f,4.f};
    for(int i=0;i<6;i++) dest[i]=float(target[i]);
    if(!good() || !still()) return 3;
    pulse=now(); moving=true;
    if(!robot->amovel(dest,vel,acc,0.f,MOVE_MODE_ABSOLUTE,MOVE_REFERENCE_BASE)){
        cancel();return 4;
    }
    next_slot++;return 0;
}catch(...){cancel();return 5;}

API grid_poll() try {
    std::lock_guard<std::mutex> guard(lock_cmd);
    if(!good() || !watcher.joinable()) return -1;
    if(moving && now()-pulse.load()>.2){cancel();return -2;}
    pulse=now();
    if(still() && close_to(snapshot().tcp,target,.25,.1) && (!moving || robot->check_motion()==0) && good()){
        moving=false; return 0;
    }
    return 1;
}catch(...){cancel();return -3;}

API grid_abort(){
    std::lock_guard<std::mutex> guard(lock_cmd);
    return cancel();
}

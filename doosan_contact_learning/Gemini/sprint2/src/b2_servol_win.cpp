// B2: one process per stage. Read-only by default. Times are QPC seconds.
#include <windows.h>
#include <shellapi.h>
#pragma comment(lib,"shell32.lib")
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>
#include "DRFLEx.h"
#define API extern "C" __declspec(dllexport) int
namespace {
using Arm=DRAFramework::CDRFLEx;
using Pose=std::array<double,6>;
std::unique_ptr<Arm> robot;
std::mutex lock_data,lock_cmd;
std::atomic<int> state{-1}, safety{-1}, access{-1};
std::atomic<bool> lost{false},fault{false},owned{false},active{false},closing{false};
std::atomic<bool> handover{false};
std::atomic<double> feedback_limit{.040};
std::atomic<double> last_send{0},last_force{0};
std::thread watcher;
bool used=false,opened=false;
struct Frame {
    Pose tcp{},flange{},joints{};
    double host=0,sync=0,seq=0,speed=0,joint_speed=0;
} frame;
constexpr int capacity=2048;
std::array<std::array<double,3>,capacity> packets{};
double now(){
    static const double hz=[](){LARGE_INTEGER x;QueryPerformanceFrequency(&x);return double(x.QuadPart);}();
    LARGE_INTEGER x;QueryPerformanceCounter(&x);return x.QuadPart/hz;
}
Frame snapshot(){std::lock_guard<std::mutex> l(lock_data);return frame;}
bool grant(){return access==MONITORING_ACCESS_CONTROL_GRANT;}
bool ready(){return safety==SAFETY_STATE_SW_RUN || safety==SAFETY_STATE_CW_RUN;}
bool allowed(){return state==STATE_STANDBY || state==STATE_MOVING;}
Pose axes{};
std::array<double,4> quaternion(const Pose& p){
    constexpr double k=3.141592653589793/360;
    double a=(p[3]+p[5])*k,b=(p[3]-p[5])*k,c=p[4]*k;
    return {-sin(c)*sin(b),sin(c)*cos(b),cos(c)*sin(a),cos(c)*cos(a)};
}
bool tilted(const Pose& p){
    auto q=quaternion(p),r=quaternion(axes);
    double dot=0;
    for(int i=0;i<4;i++) dot+=q[i]*r[i];
    return std::abs(dot)<cos(3.141592653589793/180)-1e-12;
}
void monitor(const LPMONITORING_DATA_EX d){
    if(!d){fault=true;return;}
    Frame f;
    f.host=now();f.sync=d->_tMisc._dSyncTime;
    for(int i=0;i<6;i++){
        f.tcp[i]=d->_tCtrl._tTask._fActualPos[0][i];
        f.flange[i]=d->_tCtrl._tTask._fActualPos[1][i];
        f.joints[i]=d->_tCtrl._tJoint._fActualPos[i];
        double v=d->_tCtrl._tTask._fActualVel[i],j=d->_tCtrl._tJoint._fActualVel[i];
        if(!std::isfinite(f.tcp[i]) || !std::isfinite(f.flange[i]) || !std::isfinite(f.joints[i])
           || !std::isfinite(j) || !std::isfinite(v) || !std::isfinite(f.sync)){fault=true;return;}
        if(i<3) f.speed+=v*v;
        f.joint_speed=std::max(f.joint_speed,std::abs(j));
    }
    f.speed=std::sqrt(f.speed);
    std::lock_guard<std::mutex> l(lock_data);
    if(frame.seq && (f.host<=frame.host || f.sync<=frame.sync)) fault=true;
    if(active && (f.host-frame.host>feedback_limit.load() || f.speed>25 ||
                  tilted(f.tcp) || f.joint_speed>14.32)) fault=true;
    f.seq=frame.seq+1;
    packets[int(f.seq)%capacity]={f.seq,f.host,f.sync};
    frame=f;
}
#ifdef B2_MOTION
bool motion_flag(){
    int n=0;auto a=CommandLineToArgvW(GetCommandLineW(),&n);
    if(!a) return false;
    bool flag=false;
    for(int i=1;i<n;i++) if(!wcscmp(a[i],L"--allow-motion")) flag=true;
    LocalFree(a);return flag;
}
int stage=0;
double depth=0;
Pose origin{},previous_target{};
bool safe(){
    return !lost && !fault && owned && grant() && allowed() && ready()
        && now()-snapshot().host<=feedback_limit.load() && now()-last_force.load()<=.040;
}
int halt(int mode){
    STOP_TYPE t;
    switch(mode){
        case 0: t=STOP_TYPE_SLOW;break;
        case 1: t=STOP_TYPE_QUICK;break;
        default:return 1;
    }
    if(!active.exchange(false)) return 2;
    if(lost || !grant() || !allowed()) return 3;
    try{return robot->stop(t)?0:4;}catch(...){return 5;}
}
void watchdog(){
    while(!closing){
        if(active && (!safe() || now()-last_send.load()>.040)){
            fault=true;
            std::lock_guard<std::mutex> l(lock_cmd);
            if(active) halt(1);
        }
        Sleep(1);
    }
}
#endif
}

API open_connection(const char* ip) try {
    if(used || !ip || !*ip) return 1;
    used=true;
    robot=std::make_unique<Arm>();
    robot->set_on_monitoring_data_ex(monitor);
    robot->set_on_disconnected([](){lost=true;fault=true;});
    robot->set_on_monitoring_state([](ROBOT_STATE s){
        state=s;
        if(handover && s!=STATE_SAFE_OFF && s!=STATE_STANDBY) fault=true;
        if((owned && !allowed()) || s==STATE_SAFE_STOP || s==STATE_EMERGENCY_STOP ||
           s==STATE_SAFE_STOP2 || s==STATE_SAFE_OFF2) fault=true;
    });
    robot->set_on_monitoring_safety_state([](SAFETY_STATE s){
        safety=s;
        if((active && !ready()) || (owned && (s==SAFETY_STATE_VD_STO || s==SAFETY_STATE_VD_SOS)) ||
           s==SAFETY_STATE_VD_SOS) fault=true;
    });
    robot->set_on_monitoring_access_control([](MONITORING_ACCESS_CONTROL a){
        if(handover && access==MONITORING_ACCESS_CONTROL_GRANT && a!=MONITORING_ACCESS_CONTROL_GRANT) fault=true;
        access=a;if(owned && !grant()) fault=true;
    });
    robot->set_on_log_alarm([](LPLOG_ALARM a){if(!a || a->_iLevel>=LOG_LEVEL_SYSWARN) fault=true;});
    if(!robot->open_connection(ip,12345)) return 2;
    opened=true;
    SYSTEM_VERSION ver{};
    if(!robot->setup_monitoring_version(1) || !robot->get_system_version(&ver) ||
       strncmp(ver._szRobotModel,"M0609",6) || robot->get_robot_system()!=ROBOT_SYSTEM_REAL) return 3;
    state=robot->get_robot_state();
    for(int i=0;i<500 && (snapshot().seq<3 || safety<0);i++) Sleep(10);
    if(snapshot().seq<3 || lost || safety<0) return 4;
#ifdef B2_MOTION
    watcher=std::thread(watchdog);
#endif
    return 0;
}catch(...){return 5;}

// Capture every callback regardless of Python scheduling. Refuse overwritten data.
API current_mode() try {
    return opened && !lost?int(robot->get_robot_mode()):-1;
}catch(...){return -1;}
API packet_log(int after,double* out,int* count){
    if(!opened || !out || !count || after<0) return 1;
    std::lock_guard<std::mutex> l(lock_data);
    int n=int(frame.seq)-after;
    if(n<0 || n>capacity) return 2;
    for(int i=0;i<n;i++)
        std::copy_n(packets[(after+i+1)%capacity].begin(),3,out+3*i);
    *count=n;
    return 0;
}
// tcp, flange, joints, host, sync, seq, speed, joint_speed, state, safety, grant, fault, age
API feedback(double* out){
    if(!opened || !out || lost) return 1;
    auto f=snapshot();
    std::copy(f.tcp.begin(),f.tcp.end(),out);
    std::copy(f.flange.begin(),f.flange.end(),out+6);
    std::copy(f.joints.begin(),f.joints.end(),out+12);
    out[18]=f.host;out[19]=f.sync;out[20]=f.seq;out[21]=f.speed;out[22]=f.joint_speed;
    out[23]=state;out[24]=safety;out[25]=grant();out[26]=fault;out[27]=now()-f.host;
    return f.seq?0:2;
}
#ifdef B2_MOTION
// Classify the actual preflight callback window, never a user-supplied timeout.
API configure_feedback(int after,int count,int milliseconds){
    std::lock_guard<std::mutex> l(lock_data);
    if(!opened || active || owned || after<0 || count<3 || count>capacity ||
       after>int(frame.seq)-count || int(frame.seq)-after>capacity) return 1;
    double start=packets[(after+1)%capacity][1],last=start,max_gap=0;
    for(int i=2;i<=count;i++){
        auto& p=packets[(after+i)%capacity];
        if(p[1]<=last || p[2]<=packets[(after+i-1)%capacity][2]) return 2;
        max_gap=std::max(max_gap,p[1]-last);
        last=p[1];
    }
    if(last-start<5) return 3;
    double hz=(count-1)/(last-start);
    double limit=(hz>=9 && hz<=11)?.150:.040;
    if(max_gap>limit || milliseconds!=int(limit*1000+.5)) return 4;
    feedback_limit=limit;
    return 0;
}
namespace {
Frame parked;
bool requested=false, pending=false, enable_used=false;
double grant_deadline=0;
bool idle_safety(int expected, int s){
    if(expected==STATE_SAFE_OFF) return s==SAFETY_STATE_JH_SOS || s==SAFETY_STATE_VD_STO;
    return s==SAFETY_STATE_JH_SOS || s==SAFETY_STATE_SW_SOS || s==SAFETY_STATE_CW_SOS ||
           s==SAFETY_STATE_SW_RUN || s==SAFETY_STATE_CW_RUN;
}
bool stationary_at_grant(int expected){
    auto f=snapshot();
    if(!handover || !grant() || lost || fault || active || state!=expected ||
       !idle_safety(expected, safety.load()) || now()-f.host>feedback_limit.load() ||
       f.speed>.5 || f.joint_speed>.1) return false;
    for(int i=0;i<6;i++)
        if(std::abs(f.joints[i]-parked.joints[i])>.2) return false;
    return true;
}
bool stable(int expected){
    auto start=snapshot();
    double until=now()+.45;
    while(now()<until){
        if(!stationary_at_grant(expected)) return false;
        Sleep(5);
    }
    return snapshot().seq>=start.seq+3 &&
           robot->get_robot_state()==expected && stationary_at_grant(expected);
}
}
static int acquire_control(bool start_off) try {
    const int initial=start_off?STATE_SAFE_OFF:STATE_STANDBY;
    if(!motion_flag() || !opened || fault || lost || owned || requested || state!=initial ||
       robot->get_robot_state()!=initial || !idle_safety(initial, safety.load())) return 1;
    parked=snapshot();
    if(now()-parked.host>feedback_limit.load() || parked.speed>.5 || parked.joint_speed>.1 ||
       lost || fault || state!=initial || !idle_safety(initial, safety.load())) return 1;
    requested=true;
    handover=true;
    const bool already=grant();
    if(!already && !robot->manage_access_control(MANAGE_ACCESS_CONTROL_FORCE_REQUEST)) return 2;
    double until=now()+15;
    while(now()<until && !grant() && !fault && !lost){
        if(access==MONITORING_ACCESS_CONTROL_DENY) return 3;
        Sleep(10);
    }
    if(!grant() || fault || lost) return 3;
    // Wait briefly for state to settle after authority takeover.
    until=now()+1.5;
    while(now()<until && grant() && !fault && !lost){
        if(state==STATE_STANDBY && stable(STATE_STANDBY)) return 0;
        if(state==STATE_SAFE_OFF && stable(STATE_SAFE_OFF)){
            pending=true;
            grant_deadline=now()+5;
            return 7; // ready for single guarded CONTROL_SERVO_ON
        }
        Sleep(10);
    }
    if(state==STATE_SAFE_OFF && stable(STATE_SAFE_OFF)){
        pending=true;
        grant_deadline=now()+5;
        return 7;
    }
    return 3;
}catch(...){return 6;}
API request_control(){return acquire_control(false);}
API request_air_off(){return acquire_control(true);}
API enable_after_grant() try {
    if(!pending || enable_used || !motion_flag() || now()>grant_deadline) return 1;
    pending=false;
    if(stable(STATE_STANDBY)) return 0;
    if(!stable(STATE_SAFE_OFF) || now()>grant_deadline || !stationary_at_grant(STATE_SAFE_OFF)) return 2;
    enable_used=true;
    if(!robot->set_robot_control(CONTROL_SERVO_ON)) return 3;
    double until=now()+15;
    while(now()<until && grant() && !fault && !lost){
        if(state==STATE_STANDBY && stable(STATE_STANDBY)) return 0;
        Sleep(10);
    }
    return 4;
}catch(...){return 5;}
API enter_autonomous() try {
    if(!requested || pending || owned || !motion_flag() || !stable(STATE_STANDBY)) return 1;
    owned=true;
    handover=false;
    if(!grant() || fault || lost || state!=STATE_STANDBY) return 3;
    if(robot->get_robot_mode()!=ROBOT_MODE_AUTONOMOUS &&
       !robot->set_robot_mode(ROBOT_MODE_AUTONOMOUS)) return 4;
    if(fault || !grant() ||
       !robot->set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE)) return 4;
    for(int i=0;i<300 && !ready() && !fault;i++) Sleep(10);
    return ready() && !fault && grant() && state==STATE_STANDBY?0:5;
}catch(...){return 6;}
API force_pulse(double force,double torque){
    if(!std::isfinite(force) || !std::isfinite(torque) || force<0 || torque<0 ||
       force>=(active && (stage==2 || stage==3)?10.:5.) || torque>=.5) {
        std::lock_guard<std::mutex> l(lock_cmd);
        if(active && halt(1)!=0) fault=true;
        return 1;
    }
    last_force=now();return 0;
}
API begin_path(int kind,double travel){
    std::lock_guard<std::mutex> l(lock_cmd);
    if(!opened || active || !safe() || state!=STATE_STANDBY || !std::isfinite(travel) ||
       kind<1 || kind>4 || travel<0 || travel>32) return 1;
    auto f=snapshot();
    if(f.speed>1 || f.joint_speed>.1) return 2;
    stage=kind;depth=travel;previous_target=origin=f.tcp;
    {std::lock_guard<std::mutex> g(lock_data);axes=f.tcp;}
    last_send=now();active=true;return 0;
}
API path_origin(double* out){
    std::lock_guard<std::mutex> l(lock_cmd);
    if(!opened || !active || !out) return 1;
    std::copy_n(origin.begin(),6,out);
    return 0;
}
API send_xyz(const double* xyz) try {
    std::lock_guard<std::mutex> l(lock_cmd);
    if(!active || !xyz || !safe() || now()-last_send.load()>.040) return 1;
    float target[6],velocity[2]{stage==1?30.f:20.f,5.f},acceleration[2]{150.f,20.f};
    double step=0;
    for(int i=0;i<6;i++){
        double x=i<3?xyz[i]:origin[i];
        if(!std::isfinite(x)) return 2;
        double delta=x-origin[i];
        if(i==1 && std::abs(delta)>(stage==4?1.0:.05)) return 3;
        if(stage==4 && ((i==0 && std::abs(delta)>10.00001) ||
                        (i==2 && std::abs(delta)>20.00001))) return 10;
        if(stage==1 && std::abs(delta)>10.00001) return 4;
        if((stage==2 || stage==3) && i==0 && std::abs(delta)>.05) return 5;
        if(i==2 && ((stage==2 && (delta < -depth || delta>4.1)) ||
                    (stage==3 && (delta<0 || delta>20.00001 || x<previous_target[i])))) return 6;
        step+=(x-previous_target[i])*(x-previous_target[i]);
        target[i]=float(x);
    }
    if(std::sqrt(step)>(stage==1?15.:8.)*std::min(.040,now()-last_send.load())+1e-6) return 7;
    last_send=now();
    if(!robot->servol(target,velocity,acceleration,0.0f)){fault=true;return 8;}
    if(now()-last_send.load()>.040){fault=true;return 11;}
    std::copy_n(xyz,3,previous_target.begin());
    return 0;
}catch(...){fault=true;return 9;}
API stop_safe(int mode){
    std::lock_guard<std::mutex> l(lock_cmd);
    int rc=halt(mode);
    if(rc && rc!=2) fault=true;
    return rc;
}
#endif
API close_connection() try {
    closing=true;
    if(watcher.joinable()) watcher.join();
#ifdef B2_MOTION
    if(active) halt(1);
#endif
    bool ok=!opened || robot->close_connection();
    opened=false;robot.reset();return ok?0:1;
}catch(...){return 2;}

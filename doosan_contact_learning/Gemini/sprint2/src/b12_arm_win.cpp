// B1.2, single session. No SDK control calls in the default build.
#include <windows.h>
#include <shellapi.h>
#pragma comment(lib, "shell32.lib")
#include <array>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include "DRFLEx.h"
#define API extern "C" __declspec(dllexport) int
namespace {
using Arm = DRAFramework::CDRFLEx;
using Q = std::array<double,6>;
std::unique_ptr<Arm> robot;
std::mutex data_lock, command_lock;
std::atomic<int> state{-1}, safety{-1}, access{-1};
std::atomic<bool> tripped{false}, disconnected{false}, requested{false}, running{false};
std::atomic<bool> in_flight{false}, closing{false}, off_request{false};
std::atomic<int> hover{-1};
std::atomic<ULONGLONG> pulse{0};
std::thread watchdog;
Q park{};
bool opened=false, used=false, enable_used=false, recorded=false;
struct Frame {
    Q joints{}, tcp{}, flange{};
    double seq=0, host_ms=0, controller=0, speed=0, linear=0, peak=0, peak_linear=0;
} frame;
bool granted(){return access==MONITORING_ACCESS_CONTROL_GRANT;}
bool run(){return safety==SAFETY_STATE_SW_RUN || safety==SAFETY_STATE_CW_RUN;}
bool healthy(){return opened && robot && !tripped && !disconnected;}
Frame snapshot(){std::lock_guard<std::mutex> lock(data_lock); return frame;}
bool fresh(const Frame& f){return f.seq>0 && GetTickCount64()-f.host_ms<150;}
bool envelope(const Q& q, double tolerance){
    for(int i=0;i<6;i++)
        if(!std::isfinite(q[i]) || std::abs(q[i]-park[i])>((i==3||i==4)?25.:0.)+tolerance) return false;
    return std::min(std::abs(q[3]-park[3]),std::abs(q[4]-park[4]))<=tolerance;
}
bool at_park(){
    auto f=snapshot();
    if(!healthy() || !fresh(f) || f.speed>.1 || f.linear>1.) return false;
    for(int i=0;i<6;i++) if(std::abs(f.joints[i]-park[i])>.05) return false;
    return true;
}
void receive(const LPMONITORING_DATA_EX d){
    if(!d){tripped=true;return;}
    Frame next;
    next.host_ms=double(GetTickCount64());
    next.controller=d->_tMisc._dSyncTime;
    for(int i=0;i<6;i++){
        next.joints[i]=d->_tCtrl._tJoint._fActualPos[i];
        next.tcp[i]=d->_tCtrl._tTask._fActualPos[0][i];
        next.flange[i]=d->_tCtrl._tTask._fActualPos[1][i];
        double v=d->_tCtrl._tJoint._fActualVel[i], t=d->_tCtrl._tTask._fActualVel[i];
        if(!std::isfinite(v)||!std::isfinite(t)||!std::isfinite(next.tcp[i])||
           !std::isfinite(next.joints[i])||!std::isfinite(next.flange[i])){tripped=true;return;}
        next.speed=std::max(next.speed,std::abs(v));
        if(i<3) next.linear+=t*t;
    }
    next.linear=std::sqrt(next.linear);
    if(!std::isfinite(next.controller)||next.speed>3. ||next.linear>25. ||
       (requested && !envelope(next.joints,.2))) tripped=true;
    std::lock_guard<std::mutex> lock(data_lock);
    if((requested || hover>=0) && (next.host_ms-frame.host_ms>150 || next.controller<=frame.controller)) tripped=true;
    next.seq=frame.seq+1;
    next.peak=std::max(frame.peak,next.speed);
    next.peak_linear=std::max(frame.peak_linear,next.linear);
    frame=next;
}
#ifdef B12_MOTION
bool live_flag(const wchar_t* flag){
    int count=0;
    auto args=CommandLineToArgvW(GetCommandLineW(),&count);
    if(!args) return false;
    bool found=false;
    for(int i=1;i<count;i++) if(!wcscmp(args[i],flag)) found=true;
    LocalFree(args);
    return found;
}
int halt(int mode){
    if(!robot || !requested || disconnected || !granted() ||
       (state!=STATE_MOVING && state!=STATE_STANDBY)) return 1;
    STOP_TYPE type;
    switch(mode){
        case 0: type=STOP_TYPE_SLOW; break;
        case 1: type=STOP_TYPE_QUICK; break;
        default: return 2;
    }
    return robot->stop(type)?0:3;
}
int halt_no_throw() noexcept {try{return halt(1);}catch(...){return 3;}}
void supervise(){
    while(!closing){
        if(in_flight && (tripped || !granted() || !run() || !fresh(snapshot()) ||
                        GetTickCount64()-pulse.load()>200)){
            tripped=true;
            std::lock_guard<std::mutex> lock(command_lock);
            if(in_flight.exchange(false)) halt_no_throw();
        }
        Sleep(10);
    }
}
#endif
}

API open_connection(const char* address) try {
    if(used || !address || !*address) return 1;
    used=true;
    robot=std::make_unique<Arm>();
    robot->set_on_monitoring_data_ex(receive);
    robot->set_on_disconnected([](){disconnected=true;tripped=true;});
    robot->set_on_monitoring_state([](ROBOT_STATE s){
        auto prior=state.exchange(s);
        if(hover>=0 && s!=STATE_STANDBY) tripped=true;
        if(s==STATE_SAFE_STOP || s==STATE_EMERGENCY_STOP || s==STATE_SAFE_STOP2 || s==STATE_SAFE_OFF2)
            tripped=true;
        if(requested && s!=STATE_STANDBY && !(in_flight && s==STATE_MOVING)
           && !(off_request && prior==STATE_SAFE_OFF && s==STATE_SAFE_OFF)) tripped=true;
    });
    robot->set_on_monitoring_safety_state([](SAFETY_STATE s){
        safety=s;
        if(hover>=0 && s!=hover) tripped=true;
        if(requested && s!=SAFETY_STATE_JH_SOS && !run() &&
           s!=SAFETY_STATE_SW_SOS && s!=SAFETY_STATE_CW_SOS) tripped=true;
        if(running && !run()) tripped=true;
    });
    robot->set_on_monitoring_access_control([](MONITORING_ACCESS_CONTROL a){
        access=a;
        if(requested && a!=MONITORING_ACCESS_CONTROL_GRANT) tripped=true;
    });
    robot->set_on_log_alarm([](LPLOG_ALARM a){if(!a || a->_iLevel>=LOG_LEVEL_SYSWARN) tripped=true;});
    if(!robot->open_connection(address,12345)) return 2;
    opened=true;
    if(!robot->setup_monitoring_version(1)) return 3;
    SYSTEM_VERSION ver{};
    if(!robot->get_system_version(&ver) || std::strncmp(ver._szRobotModel,"M0609",6) ||
       robot->get_robot_system()!=ROBOT_SYSTEM_REAL) return 4;
    state=robot->get_robot_state();
    for(int i=0;i<500 && (snapshot().seq<3 || safety<0);++i) Sleep(10);
    const auto f=snapshot();
    if(!fresh(f)||f.seq<3||safety<0||disconnected) return 5;
    park=f.joints;
#ifdef B12_MOTION
    if(!healthy() || !at_park()) return 6;
    const auto* cfg=robot->get_safety_configuration();
    if(!cfg) return 7;
    for(int i=0;i<6;i++){
        const double change=(i==3 || i==4)?25.:0.;
        for(auto range:{cfg->_tJointRange._Normal,cfg->_tJointRange._Reduced})
            if(!(range._fMinRange[i]<park[i]-change-.2 && range._fMaxRange[i]>park[i]+change+.2 &&
                 range._fMaxVelocity[i]>=2.)) return 8;
    }
    watchdog=std::thread(supervise);
#endif
    return 0;
} catch(...){return 9;}

API get_robot_state(){return opened && !disconnected ? state.load():-1;}
API get_robot_mode() try {return opened && !disconnected ? int(robot->get_robot_mode()):-1;}catch(...){return -1;}
API get_current_posj(double* out){
    auto f=snapshot(); if(!out||!opened||disconnected||!fresh(f)) return 1;
    std::copy(f.joints.begin(),f.joints.end(),out); return 0;
}
API get_current_posx(double* out){
    auto f=snapshot(); if(!out||!opened||disconnected||!fresh(f)) return 1;
    std::copy(f.tcp.begin(),f.tcp.end(),out); return 0;
}
// 30 doubles: actual joint/TCP/flange, state, safety, grant, run, seq,
// joint/TCP speeds, peaks, monotonic host ms, controller clock, guard latch.
API get_feedback(double* out){
    auto f=snapshot(); if(!out||!opened||disconnected||!fresh(f)) return 1;
    std::copy(f.joints.begin(),f.joints.end(),out);
    std::copy(f.tcp.begin(),f.tcp.end(),out+6);
    std::copy(f.flange.begin(),f.flange.end(),out+12);
    out[18]=state;out[19]=safety;out[20]=granted();out[21]=run();out[22]=f.seq;
    out[23]=f.speed;out[24]=f.linear;out[25]=f.peak;out[26]=f.peak_linear;
    out[27]=f.host_ms;out[28]=f.controller;out[29]=tripped;
    pulse=GetTickCount64();
    return 0;
}
API guard_hover(int expected){
    hover=expected;
    if(!healthy() || state!=STATE_STANDBY || safety!=expected ||
       (expected!=SAFETY_STATE_JH_SOS && !run())) return 1;
    return 0;
}
API close_connection() try {
    closing=true;
    if(watchdog.joinable()) watchdog.join();
#ifdef B12_MOTION
    bool stop_failed=in_flight.exchange(false) && halt_no_throw();
#endif
    bool ok=!opened || robot->close_connection();
    opened=false;
#ifdef B12_MOTION
    if(stop_failed) ok=false;
#endif
    robot.reset();
    return ok?0:1;
}catch(...){return 2;}

#ifdef B12_MOTION
// All below require the dedicated motion build. One transfer per process.
API record_park(const double* q){
    if(!q || !at_park() || recorded || requested || !watchdog.joinable()) return 1;
    for(int i=0;i<6;i++){
        constexpr double nominal[]={90.,0.,90.,0.,90.,-130.};
        if(!std::isfinite(q[i]) || std::abs(park[i]-q[i])>.05 || std::abs(q[i]-nominal[i])>.2) return 2;
    }
    std::copy(q,q+6,park.begin());
    recorded=true;
    return 0;
}
API request_control() try {
    if(!live_flag(L"--allow-motion") || !recorded || requested || !at_park() || safety!=SAFETY_STATE_JH_SOS ||
       (state!=STATE_STANDBY && state!=STATE_SAFE_OFF) ||
       get_robot_mode()!=ROBOT_MODE_MANUAL || robot->get_robot_state()!=state || !at_park()) return 1;
    off_request=state==STATE_SAFE_OFF;
    requested=true;
    return (granted() || robot->manage_access_control(MANAGE_ACCESS_CONTROL_REQUEST))?0:2;
}catch(...){return 3;}
API servo_on() try {
    // SDK aliases this to SAFE_OFF reset. No STO/SOS violation or automatic retry.
    if(!live_flag(L"--allow-servo") || enable_used || !requested || !off_request || !granted() || !at_park() ||
       state!=STATE_SAFE_OFF || safety!=SAFETY_STATE_JH_SOS ||
       get_robot_mode()!=ROBOT_MODE_MANUAL || robot->get_robot_state()!=STATE_SAFE_OFF ||
       !at_park() || !granted() || safety!=SAFETY_STATE_JH_SOS) return 1;
    enable_used=true;
    return robot->set_robot_control(CONTROL_SERVO_ON)?0:2;
}catch(...){return 3;}
API confirm_standby(){
    if(!requested || !granted() || !at_park() || state!=STATE_STANDBY ||
       safety!=SAFETY_STATE_JH_SOS) return 1;
    off_request=false; return 0;
}
API autonomous() try {
    if(confirm_standby() || robot->check_motion()!=0 || robot->get_robot_state()!=STATE_STANDBY ||
       confirm_standby()) return 1;
    if(get_robot_mode()!=ROBOT_MODE_AUTONOMOUS && !robot->set_robot_mode(ROBOT_MODE_AUTONOMOUS)) return 2;
    return get_robot_mode()==ROBOT_MODE_AUTONOMOUS?0:3;
}catch(...){return 4;}
API prepare_run() try {
    if(!requested || !granted() || !at_park() || state!=STATE_STANDBY ||
       get_robot_mode()!=ROBOT_MODE_AUTONOMOUS || !healthy()) return 1;
    return robot->set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE)?0:2;
}catch(...){return 3;}
API movej_safe(const double* dest) try {
    std::lock_guard<std::mutex> lock(command_lock);
    if(!dest || !healthy() || !requested || !granted() || !run() || state!=STATE_STANDBY ||
       off_request || in_flight || get_robot_mode()!=ROBOT_MODE_AUTONOMOUS ||
       robot->get_robot_state()!=STATE_STANDBY || robot->check_motion()!=0) return 1;
    auto f=snapshot();
    Q q{};float target[6];
    for(int i=0;i<6;i++){
        q[i]=dest[i]; target[i]=float(q[i]);
        if(std::abs(q[i]-park[i])>25.0000001 || std::abs(q[i]-f.joints[i])>8. || ((i!=3 && i!=4) && std::abs(q[i]-park[i])>1e-7)) return 2;
    }
    if(!envelope(f.joints,.05)||!envelope(q,1e-7) || f.speed>.15) return 3;
    for(int j:{3,4}) if(std::abs(f.joints[j]-park[j])>.05 && std::abs(q[7-j]-park[7-j])>1e-7) return 4;
    if(!fresh(f) || !run() || !healthy() || !granted() || state!=STATE_STANDBY) return 5;
    running=true; pulse=GetTickCount64(); in_flight=true;
    return robot->amovej(target,2.f,3.f,0.f,MOVE_MODE_ABSOLUTE)?0:6;
}catch(...){return 7;}
API arrived() try {
    if(!healthy() || !run() || !granted() || state!=STATE_STANDBY ||
        robot->check_motion()!=0 || !fresh(snapshot()) || snapshot().speed>.1) return 1;
    in_flight=false;return 0;
}catch(...){return 2;}
API stop_safe(int mode) try {
    std::lock_guard<std::mutex> lock(command_lock);
    int rc=halt(mode);
    if(!rc && mode==1) in_flight=false;
    return rc;
}catch(...){return 4;}
#endif

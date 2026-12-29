"""Offline Windows smoke test. Redirect every grid SDK call to a fake robot at compile time."""
import shutil
import subprocess
from build_b33_win import SRC, OUT, LIB, SDK, compiler_environment

FAKE = r"""
#include <cassert>
#include <string>
struct Sim {
    int requests=0, servo=0, modes=0, checks=0, stops=0, events=0, moves=0;
    std::string scenario;
    bool manage_access_control(int op){
        assert(op==MANAGE_ACCESS_CONTROL_FORCE_REQUEST && !owned && !checks);
        requests++;
        if(scenario=="alarm") fault=true;
        if(scenario=="stop") state=STATE_SAFE_STOP;
        if(scenario=="deny"){access=MONITORING_ACCESS_CONTROL_DENY;return true;}
        access=MONITORING_ACCESS_CONTROL_GRANT;
        return true;
    }
    bool set_robot_control(int op){
        assert(grant() && !fault && op==CONTROL_SERVO_ON && state==STATE_SAFE_OFF && !servo);
        servo++;
        if(scenario=="servo_failure") return false;
        state=STATE_STANDBY; safety=SAFETY_STATE_JH_SOS;
        if(scenario=="servo_alarm") fault=true;
        if(scenario=="settling" || scenario=="shift" || scenario=="overspeed"){
            std::lock_guard<std::mutex> guard(lock_data);
            frame.speed=scenario=="overspeed"?15.01:1.5;
            frame.joint_speed=.8;
            if(scenario=="shift") frame.tcp[0]=frame.flange[0]=1.;
        }
        return true;
    }
    bool set_robot_mode(int mode){
        assert(grant() && owned && state==STATE_STANDBY && mode==ROBOT_MODE_AUTONOMOUS);
        modes++;
        return true;
    }
    int get_robot_mode(){assert(modes==1);return ROBOT_MODE_AUTONOMOUS;}
    bool set_safety_mode(int mode,int event){
        assert(modes==1 && mode==SAFETY_MODE_AUTONOMOUS && event==SAFETY_MODE_EVENT_MOVE);
        if(++events==2){
            assert(moves==1 && state==STATE_STANDBY && grant() && !fault);
            assert(safety==SAFETY_STATE_SW_SOS || safety==SAFETY_STATE_CW_SOS);
            if(scenario=="refused") return false;
            if(scenario=="timeout") return true;
        }
        safety=scenario=="cw_sos"?SAFETY_STATE_CW_RUN:SAFETY_STATE_SW_RUN;
        return true;
    }
    double pending_at=0;
    int check_motion(){
        assert(grant() && owned && modes==1);
        assert(ready() || safety==SAFETY_STATE_SW_SOS || safety==SAFETY_STATE_CW_SOS);
        checks++;
        if(checks==3 && scenario=="settling") return -1;
        if(checks==2 && (scenario=="busy" || scenario=="init")){
            pending_at=now();
            return scenario=="busy"?2:1;
        }
        if(checks==3 && pending_at) assert(now()-pending_at>=.100);
        return 0;
    }
    bool stop(int type){assert(type==STOP_TYPE_QUICK);stops++;return true;}
    template<typename... Args> bool amovel(float*,float* vel,Args...){
        assert(ready() && grant() && !fault && state==STATE_STANDBY);
        moves++;
        assert(vel[0]==5.f && vel[1]==2.f);
        state=STATE_MOVING;
        return true;
    }
} sim;
Sim *fake_robot=&sim;
#define robot fake_robot
"""
MAIN = r"""
int main(int argc,char** argv){
    assert(argc==3);
    sim.scenario=argv[2];
    bool off=sim.scenario!="standby";
    state=off?STATE_SAFE_OFF:STATE_STANDBY;
    safety=off?SAFETY_STATE_VD_STO:SAFETY_STATE_JH_SOS;
    opened=true;
    Pose p={0.,0.,382.,179.,-178.,0.};
    assert(goal(1,p)[3]==-176.);
    p[3]=-179.;
    assert(goal(2,p)[3]==176.);
    frame.tcp=frame.flange=p;
    frame.joints[4]=60; frame.host=now();frame.seq=10;
    std::thread feedback_sim([](){
        while(!closing){
            Sleep(100);
            std::lock_guard<std::mutex> guard(lock_data);
            frame.host=now();frame.seq++;frame.speed=frame.joint_speed=0;
        }
    });
    int result=grid_arm(p.data(),state,safety);
    bool pending=sim.scenario=="busy" || sim.scenario=="init";
    bool sos=sim.scenario=="sw_sos" || sim.scenario=="cw_sos";
    bool blocked=sim.scenario=="refused" || sim.scenario=="timeout";
    bool pass=sos || blocked || pending || sim.scenario=="off" || sim.scenario=="standby" || sim.scenario=="settling";
    assert(sim.requests==1 && sim.checks==0 && (result==0)==pass);
    assert(sim.servo==int((pass && off) || sim.scenario=="servo_failure" || sim.scenario=="servo_alarm"
                         || sim.scenario=="shift" || sim.scenario=="overspeed"));
    assert(sim.modes==int(pass));
    if(pass){
        assert(grid_step(0)==0 && sim.checks==1 && grid_poll()==0);
        assert(grid_arm(p.data(),state,safety)!=0);
        auto f=snapshot();
        assert(corridor(f));
        f.speed=15.01;assert(!corridor(f));
        f=snapshot();f.joint_speed=14.33;assert(!corridor(f));
        f=snapshot();f.tcp[0]=f.flange[0]=10.;assert(corridor(f));
        f.tcp[0]=f.flange[0]=10.01;assert(!corridor(f));
        f=snapshot();f.tcp[2]=f.flange[2]=378.99;assert(!corridor(f));
        f=snapshot();f.tcp[3]=f.flange[3]=-170.9;assert(!corridor(f));
        f=snapshot();f.tcp[4]=f.flange[4]=-176.9;assert(!corridor(f));
        f=snapshot();f.joints[0]=20.1;assert(!corridor(f));
        f=snapshot();f.host=now()-.351;assert(!corridor(f));
        assert(grid_step(1)==0);
        for(int i=0;i<50;i++) assert(grid_poll()==1);
        assert(sim.checks==1);
        {
            std::lock_guard<std::mutex> guard(lock_data);
            frame.tcp=frame.flange=target;
            frame.speed=.6515; frame.joint_speed=.0936;
        }
        state=STATE_STANDBY;
        if(sos || blocked){
            safety=sim.scenario=="cw_sos"?SAFETY_STATE_CW_SOS:SAFETY_STATE_SW_SOS;
            assert(grid_poll()==0 && !moving && !fault && !grid_fault_code());
            for(int i=0;i<11;i++){
                Sleep(100);
                assert(grid_poll()==0 && still() && sim.events==1);
            }
            for(int i=0;i<10;i++){
                Sleep(33);
                assert(grid_poll()==0 && !fault && sim.moves==1);
            }
            double start=now();
            int rc=grid_step(2);
            assert(sim.events==2);
            if(blocked){
                assert(rc!=0 && fault && sim.moves==1 && !moving);
                if(sim.scenario=="timeout") assert(now()-start>=3.);
            }else{
                assert(rc==0 && ready() && moving && sim.moves==2);
                {
                    std::lock_guard<std::mutex> guard(lock_data);
                    frame.tcp=frame.flange=target;
                }
                state=STATE_STANDBY;
                assert(grid_poll()==0 && !fault && !moving && sim.checks==3);
                assert(grid_step(3)==0 && sim.events==2);
                safety=sim.scenario=="cw_sos"?SAFETY_STATE_VD_STO:SAFETY_STATE_VD_SOS;
                assert(grid_poll()<0 && fault && sim.stops==1 && !moving);
                assert(grid_step(4)!=0 && sim.events==2 && sim.moves==3);
            }
            closing=true;
            feedback_sim.join();
            watcher.join();
            return 0;
        }
        if(pending){
            assert(grid_poll()==1 && moving && !fault && sim.stops==0 && sim.checks==2);
            assert(grid_poll()==1 && sim.checks==2);
            Sleep(110);
            assert(grid_poll()==0 && !moving && !fault && sim.stops==0);
        }
        for(int i=0;i<50;i++) assert(grid_poll()==0);
        assert(sim.checks==(pending?3:2));
        assert(grid_step(2)==0);
        if(sim.scenario=="settling"){
            {
                std::lock_guard<std::mutex> guard(lock_data);
                frame.tcp=frame.flange=target;
            }
            state=STATE_STANDBY;
            assert(grid_poll()==-4 && grid_fault_code()==16);
        }
        else if(sim.scenario=="off") pulse=now()-1.01;
        else fault=true;
        for(int i=0;i<100 && moving;i++) Sleep(5);
        assert(!moving && fault && sim.stops==1);
    }
    closing=true;
    feedback_sim.join();
    if(watcher.joinable()) watcher.join();
    return 0;
}
"""


def main():
    env=compiler_environment()
    path=OUT/"offline_mock.cpp"
    code=SRC.read_text()
    assert code.count("#include <cstdio>")==1
    path.write_text(code.replace("#include <cstdio>","#include <cstdio>\n"+FAKE)+MAIN)
    subprocess.run([shutil.which("cl.exe",path=env["PATH"]),"/nologo","/EHsc","/std:c++17",
                    "/MD","/DNOMINMAX","/I"+str(SRC.parent),"/I"+str(SDK/"include"),str(path),
                    "/link","/LIBPATH:"+str(LIB),"DRFLWin64.lib","PocoFoundation.lib","PocoNet.lib"],
                   cwd=OUT,env=env,check=True)
    for case in ["alarm","stop","deny","servo_failure","off","standby","settling","servo_alarm",
                 "overspeed","shift","busy","init","sw_sos","cw_sos","refused","timeout"]:
        subprocess.run([str(OUT/"offline_mock.exe"),"--allow-motion",case],cwd=OUT,check=True,timeout=10)
        print("mock PASS",case,flush=True)


if __name__=="__main__":
    main()

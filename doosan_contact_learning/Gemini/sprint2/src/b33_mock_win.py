"""Offline Windows smoke test. Redirect every grid SDK call to a fake robot at compile time."""
import shutil
import subprocess
from build_b33_win import SRC, OUT, LIB, SDK, compiler_environment

FAKE = r"""
#include <cassert>
#include <string>
struct Sim {
    int requests=0, servo=0, modes=0, checks=0;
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
        if(scenario=="settling"){
            std::lock_guard<std::mutex> guard(lock_data);
            frame.speed=.22;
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
        safety=SAFETY_STATE_SW_RUN;
        return true;
    }
    int check_motion(){assert(grant() && owned && ready() && modes==1);checks++;return 0;}
    bool stop(int){std::abort();}
    template<typename... Args> bool amovel(Args...){std::abort();}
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
            frame.host=now();frame.seq++;frame.speed=0;
        }
    });
    int result=grid_arm(p.data(),state,safety);
    bool pass=sim.scenario=="off" || sim.scenario=="standby" || sim.scenario=="settling";
    assert(sim.requests==1 && sim.checks==0 && (result==0)==pass);
    assert(sim.servo==int((pass && off) || sim.scenario=="servo_failure" || sim.scenario=="servo_alarm"));
    assert(sim.modes==int(pass));
    if(pass){
        assert(grid_step(0)==0 && sim.checks==1 && grid_poll()==0);
        assert(grid_arm(p.data(),state,safety)!=0);
        auto f=snapshot();
        assert(corridor(f));
        f.speed=15.01;assert(!corridor(f));
        f=snapshot();f.joint_speed=14.33;assert(!corridor(f));
        f=snapshot();f.tcp[0]=f.flange[0]=6.61;assert(!corridor(f));
        f=snapshot();f.tcp[2]=f.flange[2]=381.49;assert(!corridor(f));
        f=snapshot();f.tcp[3]=f.flange[3]=-173.4;assert(!corridor(f));
        f=snapshot();f.host-=.151;assert(!corridor(f));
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
    for case in ["alarm","stop","deny","servo_failure","off","standby","settling","servo_alarm"]:
        subprocess.run([str(OUT/"offline_mock.exe"),"--allow-motion",case],cwd=OUT,check=True,timeout=10)
        print("mock PASS",case,flush=True)


if __name__=="__main__":
    main()

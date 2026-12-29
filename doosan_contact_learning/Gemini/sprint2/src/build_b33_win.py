"""Build B3 Windows x64 C ABI libraries from the local vendor SDK."""
from pathlib import Path
import os
import shutil
import subprocess
import hashlib
import json

ROOT = Path(__file__).resolve().parents[3]
SDK = ROOT.parent/"BINARY_GL010118_20230324A"
LIB = SDK/"library/Windows/64bits"
OUT = ROOT/"outputs/gemini_sprint2/B3/b33_grid/bin"
SRC = Path(__file__).with_name("b33_grid_win.cpp").resolve()


def fingerprints():
    paths = [SRC, SRC.with_name("b2_servol_win.cpp"), *sorted(OUT.glob("*.dll"))]
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def compiler_environment():
    OUT.mkdir(exist_ok=True, parents=True)
    env = dict(os.environ, TMP=str(OUT), TEMP=str(OUT))
    if not shutil.which("cl"):
        finder = Path(env["PROGRAMFILES(X86)"])/"Microsoft Visual Studio/Installer/vswhere.exe"
        install = subprocess.check_output([finder,"-latest","-products","*","-requires",
            "Microsoft.VisualStudio.Component.VC.Tools.x86.x64","-property","installationPath"],
            text=True).strip()
        bat = Path(install)/"VC/Auxiliary/Build/vcvars64.bat"
        lines = subprocess.check_output('cmd.exe /d /s /c ""'+str(bat)+'" >nul && set"',
                                        cwd=OUT, env=env).decode("mbcs", errors="replace")
        env.update({k.upper():v for k,_,v in (line.partition("=") for line in lines.splitlines()) if k})
    return env


def main():
    env = compiler_environment()
    for dll in ("DRFLWin64","PocoFoundation64","PocoNet64"):
        shutil.copyfile(LIB/(dll+".dll"), OUT/(dll+".dll"))
    for name, flags in (("b33_grid_win", []),):
        subprocess.run([shutil.which("cl.exe",path=env["PATH"]),"/nologo","/LD","/EHsc","/std:c++17",
                        "/O2","/MD","/DNOMINMAX","/I"+str(SDK/"include"),*flags,str(SRC),
                        "/Fo"+name+".obj","/link","/MACHINE:X64","/OUT:"+name+".dll",
                        "/LIBPATH:"+str(LIB),"Shell32.lib","DRFLWin64.lib","PocoFoundation.lib","PocoNet.lib"],
                       cwd=OUT, env=env, check=True)
    (OUT/"build.json").write_text(json.dumps(fingerprints()))


if __name__ == "__main__":
    main()

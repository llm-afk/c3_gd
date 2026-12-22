"""Run only isolated software regressions, never enumerate CAN or J-Link hardware."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic
from report import HERE, ROOT, SIM, UI, dump, versions, summarize


def main():
    if not __debug__:
        raise RuntimeError("需要启用 Python 断言")
    p=argparse.ArgumentParser()
    p.add_argument("--full",action="store_true",help="构建固件并执行全部离线回归")
    p.add_argument("--baseline",type=Path)
    a=p.parse_args()
    stamp=datetime.now(timezone.utc)
    out=HERE/"results"/stamp.strftime("%Y%m%dT%H%M%S.%fZ")
    out.mkdir(parents=True)
    print(out,flush=True)
    state=dict(mode="simulation",started=stamp.isoformat(),python=sys.version,steps=[],status="running")
    def save():
        dump(out/"manifest.json",state)
    def step(label,cwd,args,deadline=180):
        entry=dict(name=label,command=args,status="running")
        state["steps"].append(entry)
        save()
        start=monotonic()
        print(label,flush=True)
        try:
            with (out/(label+".log")).open("wb") as f:
                subprocess.run([sys.executable,"-B",*args],cwd=cwd,stdout=f,stderr=subprocess.STDOUT,
                               env=dict(os.environ,QT_QPA_PLATFORM="offscreen",PYTHONUTF8="1",
                                        MAKEFLAGS="-j5 -s",PYTHONPATH="",PYTHONOPTIMIZE="",C3_REPORT_DIR=str(out)),
                               check=True,timeout=deadline)
            entry["status"]="passed"
        except BaseException:
            entry["status"]="failed"
            raise
        finally:
            entry["elapsed_s"]=round(monotonic()-start,3)
            save()
    try:
        if a.full:
            step("firmware",ROOT,["2.Firmware/tools/verify_c3.py"],480)
        state["versions"]=versions()
        save()
        step("contracts",HERE,["-m","unittest","discover","-v"])
        if a.full:
            step("console",UI,["-m","unittest","discover","-s","tests","-v"])
            for case in ("test_console","test_firmware","test_stall","check_mcp"):
                step(case,UI,["-m","tests."+case])
            step("mock_rpc",SIM,["cosim/test_rpc.py"])
            for case in ("verify","test_task_view","test_iap_recovery"):
                step(case,SIM,[case+".py"],300)
        step("mcp",SIM,["test_mcp.py"],210)
        cycle=json.loads((out/"mcp_cycle.json").read_text(encoding="utf8"))
        if not cycle["passed"] or cycle["source"]!="simulation":
            raise RuntimeError("仿真未完成")
        summarize(out,cycle["events"],a.baseline)
        if versions()!=state["versions"]:
            raise RuntimeError("运行期间源码或固件发生变化")
        state["status"]="passed"
    except BaseException as e:
        state.update(status="failed",error=repr(e))
        raise
    finally:
        state["finished"]=datetime.now(timezone.utc).isoformat()
        save()
    print("PASS",out)


if __name__=="__main__":
    main()

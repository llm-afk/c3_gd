"""Run the real stdio client and an isolated GUI process. Never open a CAN device."""
import asyncio
import os
from pathlib import Path
import subprocess
import sys
from time import perf_counter

ROOT=Path(__file__).resolve().parents[1]


async def check(pid):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    server=StdioServerParameters(command=sys.executable,args=["-B",str(ROOT/"app/mcp_server.py")])
    async with stdio_client(server) as streams, ClientSession(*streams) as cl:
        await cl.initialize()
        tools=await cl.list_tools()
        print([t.name for t in tools.tools])
        result=await cl.call_tool("list_sessions",{})
        assert not result.is_error and pid in result.structured_content["pids"],result
        result=await cl.call_tool("session_snapshot",{"pid":pid})
        assert not result.is_error,result
        data=result.structured_content
        print(data)
        bench=await cl.call_tool("bench_snapshot",{"pid":pid})
        assert not bench.is_error,bench
        view=bench.structured_content["bench"]
        assert view["source"]=="simulation"
        if data["online"]:
            assert view["bench"]=="500" and view["meter"]["sim_ms"]==view["encoder"]["sim_ms"]
            assert view["supply"]["voltage"]==48
        else:
            assert view["meter"] is None
        assert data["mode"]=="simulation" and data["pid"]==pid
        assert data["feedback"] is None and not data["online"]


if __name__=="__main__":
    if "--ui" in sys.argv:
        os.environ["QT_QPA_PLATFORM"]="offscreen"
        sys.path.insert(0,str(ROOT))
        from app.ui.window import W,Window,QTimer
        from app.ui.session_bridge import SessionBridge
        app=W.QApplication([])
        w=Window(auto=False,simulation=True)
        w.bridge=SessionBridge(w)
        assert w.bridge.isListening()
        w.show()
        QTimer.singleShot(30000,app.quit)
        print("ready",flush=True)
        app.exec()
    else:
        proc=subprocess.Popen([sys.executable,"-B",__file__,"--ui"],stdout=subprocess.PIPE)
        try:
            assert proc.stdout.readline().strip()==b"ready"
            asyncio.run(check(proc.pid))
        finally:
            if proc.poll() is None: proc.terminate()
            proc.wait()

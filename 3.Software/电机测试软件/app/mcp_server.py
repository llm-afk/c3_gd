"""Read-only MCP facade for a running C3 GUI."""
import json
import os
from typing import Any
from PySide6.QtCore import QCoreApplication
from PySide6.QtNetwork import QLocalSocket
from mcp.server import MCPServer

server=MCPServer("c3-motor-ui", instructions="按 pid 读取上位机会话。实机只读。")


@server.tool()
def list_sessions() -> dict[str, Any]:
    """列出当前电脑上电机测试软件的进程号。独立拖出的面板仍属于同一会话。"""
    prefix="C3MotorUI-"
    names=os.listdir(r"\\.\pipe")
    return {"pids":sorted({int(n[len(prefix):]) for n in names
                           if n.startswith(prefix) and n[len(prefix):].isdigit()})}


@server.tool()
def session_snapshot(pid:int) -> dict[str, Any]:
    """读取指定上位机当前节点、PDO、故障、SDO、IAP 和预览状态。缺失或过期的反馈为 null。"""
    if not 0 < pid <= 0xffffffff:
        raise ValueError("无效进程号")
    socket=QLocalSocket()
    socket.setReadBufferSize(16384)
    socket.connectToServer(f"C3MotorUI-{pid}")
    if not socket.waitForConnected(500):
        raise RuntimeError("上位机会话不存在或无访问权限")
    if not socket.canReadLine():
        socket.waitForReadyRead(750)
    if not socket.canReadLine():
        raise RuntimeError("上位机未返回完整快照")
    data=json.loads(bytes(socket.readLine()))
    if data.get("pid")!=pid or data.get("schema")!=1:
        raise ValueError("会话或接口版本不匹配")
    return data


@server.tool()
def bench_snapshot(pid:int) -> dict[str, Any]:
    """读取同一上位机的台架、外置编码器、测功机、对拖和电源快照。torque_raw 未标定。"""
    state=session_snapshot(pid)
    return {key:state[key] for key in ("pid","mode","node","observed_ns","bench")}



def _request(pid,node,mode,op,**args):
    if mode != "hardware" or op not in ("read","samples"):
        raise ValueError("会话模式或操作无效")
    if not 0 < pid <= 0xffffffff or not 1 <= node <= 127:
        raise ValueError("无效进程号或节点")
    sock = QLocalSocket()
    prefix = "C3MotorRead"
    sock.setReadBufferSize(262144)
    sock.connectToServer(f"{prefix}-{pid}")
    if not sock.waitForConnected(500):
        raise RuntimeError("指定模式的上位机未运行")
    sock.write(json.dumps(dict(op=op,node=node,**args),allow_nan=False).encode()+b"\n")
    sock.flush()
    from time import monotonic
    end = monotonic()+3
    while not sock.canReadLine() and monotonic()<end:
        if not sock.waitForReadyRead(max(1,int((end-monotonic())*1000))):
            break
    if not sock.canReadLine():
        raise RuntimeError("未收到应答，结果未知，请核对快照")
    result = json.loads(bytes(sock.readLine()))
    if "error" in result:
        raise RuntimeError(result["error"])
    return dict(mode=mode,pid=pid,node=node,**result)


@server.tool()
def read_parameter(pid:int,node:int,mode:str,index:int) -> dict[str,Any]:
    """指定 hardware，由上位机发送一帧 SDO 读请求。任务期间拒绝。"""
    return _request(pid,node,mode,"read",index=index)


@server.tool()
def pdo_samples(pid:int,node:int,mode:str,stream:str="",cursor:int=-1,limit:int=256) -> dict[str,Any]:
    """读取最近的原始 PDO，续读传上次 stream 和 cursor。host_s 是主机单调时钟秒。"""
    return _request(pid,node,mode,"samples",stream=stream,cursor=cursor,limit=limit)



if __name__=="__main__":
    app=QCoreApplication([])
    server.run(transport="stdio")

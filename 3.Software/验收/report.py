"""Versioned results for the isolated C3 commissioning cycle."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import zlib

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
SIM=HERE.parent/"C3仿真"
UI=HERE.parent/"电机测试软件"


def dump(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")


def versions():
    def git(path,*args):
        return subprocess.check_output(["git","-C",str(path),*args]).decode().strip()
    result={}
    for name in ("c3","c3_app","c3_boot"):
        base=ROOT if name=="c3" else ROOT/"2.Firmware"/name
        meta={"commit":git(base,"rev-parse","HEAD"),"dirty":bool(git(base,"status","--porcelain"))}
        sources=git(base,"-c","core.quotePath=false","ls-files","-z","--cached","--others","--exclude-standard")
        digest=sha256()
        for rel in sorted(sources.strip("\0").split("\0")):
            f=base/rel
            if f.is_file() and (f.suffix in (".c",".h",".py",".pyw",".S",".s",".ld",".mk",".txt") or f.name=="Makefile"):
                digest.update(rel.encode()+b"\0"+sha256(f.read_bytes()).digest())
        meta["source_sha256"]=digest.hexdigest()
        if name!="c3":
            image=(base/"build"/(name+".bin")).read_bytes()
            if len(image)<39 or zlib.crc32(image[:-4])!=int.from_bytes(image[-4:],"little"):
                raise ValueError(f"{name} CRC 错误")
            meta.update(bytes=len(image),crc32=image[-4:][::-1].hex(),sha256=sha256(image).hexdigest(),
                        image_commit=image[-32:-12].hex())
            if meta["image_commit"]!=meta["commit"]:
                raise ValueError(f"{name} 镜像提交与源码不一致")
        result[name]=meta
    return result


def table(path,rows):
    with path.open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)


def summarize(out,events,previous=None):
    points=[]
    samples=[]
    config=next(e["configuration"] for e in events if "configuration" in e)
    dump(out/"config.json",config)
    by_id={}
    stream=None
    for e in events:
        if "point" not in e:
            continue
        s=e["snapshot"]
        b=s["bench"]
        page=e["raw"]
        if s["mode"]!="simulation" or b["source"]!="simulation" or b["bench"]!="500" or s["node"]!=1:
            raise ValueError("仿真会话或台架不匹配")
        if stream and stream!=page["stream"]:
            raise ValueError("采集期间会话变化")
        stream=page["stream"]
        if page["overwritten"] or page["transport_overwritten"]:
            raise ValueError("波形缓存覆盖")
        for i,row in enumerate(page["rows"],page["start"]):
            sample=dict(zip(page["fields"],row,strict=True))
            sample["host_ns"]=round(sample.pop("host_s")*1e9)
            by_id[i]=dict(seq=i,**sample)
        item=dict(point=e["point"],observed_ns=s["observed_ns"],feedback_ns=s["feedback_ns"],
                  pwm=int(b["pwm_enabled"]),**s["feedback"])
        for part in ("encoder","meter","drive","supply"):
            item.update({part+"_"+k:v for k,v in b[part].items()})
        item["encoder_skew_ms"]=(item["encoder_laptop_ns"]-item["feedback_ns"])*1e-6
        if abs(item["encoder_skew_ms"])>100:
            raise ValueError("台架快照与反馈时间差超过 100 ms")
        item["speed_delta_rad_s"]=item["speed_rad_s"]-item["encoder_rpm"]*6.283185307179586/60
        points.append(item)
    samples=[by_id[i] for i in sorted(by_id)]
    if not points or not samples:
        raise ValueError("无采样")
    table(out/"pdo.csv",samples)
    table(out/"points.csv",points)
    metrics={"source":"simulation","protocol":"c3-mcp-cycle-v1","config":config,
             "points":{r["point"]:{k:r[k] for k in ("speed_rad_s","torque_nm","meter_torque_nm","speed_delta_rad_s")} for r in points}}
    dump(out/"metrics.json",metrics)
    old={}
    if previous:
        ref=json.loads((previous/"metrics.json").read_text(encoding="utf8"))
        if any(ref[k]!=metrics[k] for k in ("source","protocol","config")):
            raise ValueError("基线来源、工况版本或参数不同")
        old=ref["points"]
        if old.keys()!=metrics["points"].keys():
            raise ValueError("基线测试点不匹配")
        table(out/"delta.csv",[dict(point=p,**{k:v-old[p][k] for k,v in row.items()})
                               for p,row in metrics["points"].items()])
    text=["# C3 离线仿真记录","","数据来自虚拟轴和 500 N·m 台架模型，不能用于实机验收。",
          f"采集 {len(samples)} 行 PDO，{len(points)} 个检查点。采样仅覆盖记录窗口，校准和辨识期间 MIT 暂停。",
          "","| 工况 | 输出速度 rad/s | 传感器 N·m | 编码器时差 ms | 相对基线速度变化 rad/s |",
          "|---|---:|---:|---:|---:|"]
    for r in points:
        name=r["point"]
        delta=("%.4f"%(r["speed_rad_s"]-old[name]["speed_rad_s"])) if old else "—"
        text.append(f'| {name} | {r["speed_rad_s"]:.4f} | {r["meter_torque_nm"]:.4f} | {r["encoder_skew_ms"]:.1f} | {delta} |')
    (out/"report.md").write_text("\n".join(text)+"\n",encoding="utf8")
    # Break traces across missing windows, never interpolate over non-MIT tasks.
    start=samples[0]["host_ns"]
    span=max(1,samples[-1]["host_ns"]-start)
    svg=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1050 490"><rect width="100%" height="100%" fill="#101722"/>',
         '<g fill="#e7edf7" font-family="sans-serif"><text x="20" y="28">C3  ·  SIMULATION     /     target (red)     feedback (teal)</text>']
    for n,(label,key) in enumerate([("rad/s","speed_rad_s"),("N·m","torque_nm")]):
        y=143+210*n
        keys=["target_rad_s" if n==0 else "target_nm",key]
        scale=max(1,max(abs(r[k]) for r in samples for k in keys))
        for sign in (-1,0,1):
            h=y-sign*85
            svg.append(f'<text x="10" y="{h+4}">{scale*sign:.2f}</text><path d="M70 {h}H1030" stroke="#364557"/>')
        svg.append(f'<text x="80" y="{y-92}">{label}</text>')
        for k,color in zip(keys,("#ff6970","#75d7ce")):
            path=[]
            for j,r in enumerate(samples):
                move=not j or r["seq"]!=samples[j-1]["seq"]+1 or r["host_ns"]-samples[j-1]["host_ns"]>20000000
                path.append(("M" if move else "L")+f'{70+960*(r["host_ns"]-start)/span:.2f} {y-85*r[k]/scale:.2f}')
            svg.append(f'<path fill="none" stroke="{color}" stroke-width="1.2" d="{"".join(path)}"/>')
    for i in range(6):
        svg.append(f'<text x="{70+186*i}" y="474">{span*i/5e9:.1f} s</text>')
    (out/"wave.svg").write_text("".join(svg)+"</g></svg>",encoding="utf8")

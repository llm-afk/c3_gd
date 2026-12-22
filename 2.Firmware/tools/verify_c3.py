"""Build both C3 images, check their boot vectors and CRCs, then run native tests."""

import argparse
from pathlib import Path
import shutil
import tempfile
import time
from verify_upload import Upload
import struct
import subprocess
import sys

from inspect_bin import inspect
from package_bin import CRC_FIELD, STAGING_CAPACITY, TRAILER_FIELDS


FIRMWARE = Path(__file__).resolve().parents[1]
IMAGES = (
    ("c3_boot", 0x08000000, 32 * 1024),
    ("c3_app", 0x08016000, STAGING_CAPACITY),
)


def check_image(path, base, capacity):
    data = path.read_bytes()
    body_size = len(data) - TRAILER_FIELDS.size - CRC_FIELD.size
    if body_size < 10 or len(data) > capacity:
        raise ValueError(f"{path.name} 长度异常，整包 {len(data)} 字节，分区 {capacity} 字节")
    if inspect(path):
        raise ValueError(f"{path.name} CRC32 校验失败")

    if base == 0x08016000 and data[-12:-4] != b"C3APP001":
        raise ValueError("App 缺少型号标记")
    if base == 0x08000000 and struct.unpack_from("<4I", data, 0x220) != (
        0x31423343, 0x08014000, 0x08040000, STAGING_CAPACITY
    ):
        raise ValueError("Boot 声明的搬运布局与 App 不一致")
    stack, reset = struct.unpack_from("<II", data)
    if not (0x20000000 < stack <= 0x20030000) or stack & 7:
        raise ValueError(f"{path.name} 初始栈顶异常 0x{stack:08X}")
    # The first Thumb halfword must fit after the two vectors and before the trailer.
    entry = reset & ~1
    if not (reset & 1) or not (base + 8 <= entry <= base + body_size - 2):
        raise ValueError(f"{path.name} 复位向量异常 0x{reset:08X}")


class Pipe:
    """Pass IAP PDO payloads through a host build of the App."""

    def __init__(self, process):
        self.process = process
        self.answer = None
        self.frames = 0

    def start_iap(self, data):
        self.process.stdin.write(bytes([len(data)]) + data)
        self.process.stdin.flush()
        self.answer = self.process.stdout.read(8)
        if len(self.answer) != 8:
            raise ValueError("模拟设备未返回完整 IAP 应答")
        self.frames += 1


def verify_transfer(image):
    sys.path.insert(0, str(FIRMWARE / "c3_app/tests"))
    from model_sources import APP, CONTROL, CFLAGS
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        adapter, stage, marker = folder/"device.exe", folder/"stage.bin", folder/"request.bin"
        subprocess.run(["gcc", *CFLAGS, "tests/update_pipe.c", "app/com_can.c", *CONTROL, "-lm", "-o", adapter],
                       cwd=APP, check=True)
        job = Upload(image.read_bytes())
        with subprocess.Popen([adapter, stage, marker], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            bus = Pipe(proc)
            try:
                def probe(cs, command, value=0, extra=b"", tag=0x1f50, expected=0x80, result=0):
                    import struct
                    bus.start_iap(struct.pack("<BHBI", cs, tag, command, value) + extra)
                    assert bus.answer == struct.pack("<BHBI", expected, tag, command, result), bus.answer
                probe(0x40, 0, expected=0x43)
                bus.start_iap(bytes.fromhex("23 34 12 01 80 00 00 00"))
                assert bus.answer == b"\x80" + bytes(7)
                probe(0x23, 1, 128, expected=0x60)
                probe(0x40, 0, expected=0x43, result=1)
                probe(0x23, 1, 128)
                probe(0x23, 3)
                probe(0xc3, 2, 1, bytes(56))
                probe(0xc3, 2, 0)
                probe(0xc3, 2, 0, bytes(56), expected=0x60, result=56)
                probe(0xc3, 2, 0, bytes(56))
                probe(0x2f, 4, 1, expected=0x60, result=56)
                probe(0x40, 0, expected=0x43)
                bus.frames = 0
                while not job.result:
                    job.step(bus, time.monotonic())
                if not job.committed:
                    raise ValueError(job.result)
                transfer_frames = bus.frames
                probe(0x40, 0, expected=0x43, result=2)
                probe(0x23, 1, 128)
                proc.stdin.close()
                if proc.wait(timeout=10):
                    raise ValueError("模拟设备提交失败")
            finally:
                if proc.poll() is None:
                    proc.kill()
        if stage.read_bytes() != job.image:
            raise ValueError("暂存区与发送的 App 不一致")
        print(f"PASS offline IAP PDO to App: {transfer_frames} frames, {job.offset} bytes", flush=True)
        subprocess.run([sys.executable, FIRMWARE/"c3_boot/tests/run.py", stage, marker], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--product", action="store_true", help="Verify build/product outputs")
    parser.add_argument("--compact", action="store_true", help="Build in build/compact")
    options = parser.parse_args()
    if options.product and options.compact:
        parser.error("Select a single build directory")
    build = "build/product" if options.product else "build/compact" if options.compact else "build"
    make = shutil.which("make") or shutil.which("mingw32-make")
    if not make:
        parser.error("GNU Make not found (make or mingw32-make)")
    for name, base, capacity in IMAGES:
        project = FIRMWARE / name
        subprocess.run([make, "-C", project, f"BUILD={build}", f"PYTHON={sys.executable}"], check=True)
        print(f"检查 {name}.bin", flush=True)
        check_image(project / build / f"{name}.bin", base, capacity)
    verify_transfer(FIRMWARE / "c3_app" / build / "c3_app.bin")
    subprocess.run([sys.executable, "-B", FIRMWARE / "c3_app/tests/run.py"], check=True)
    print("C3 主机验证通过")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(f"C3 主机验证失败，{error}")

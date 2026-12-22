"""Compile the actual Boot copy logic against a NOR flash model. No probe access."""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as work:
    test = Path(work) / "boot_test.exe"
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2",
                    "-Iapp", "tests/iap_test.c", "app/iap.c",
                    "app/c3_image.c", "-o", test], cwd=root, check=True)
    subprocess.run([test, *sys.argv[1:]], check=True, timeout=240)

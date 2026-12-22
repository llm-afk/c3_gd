"""Append the C3 metadata and CRC32 trailer to a firmware binary."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import struct
import subprocess
from tempfile import TemporaryDirectory
import zlib


TRAILER_FIELDS = struct.Struct("<H5B20s8s")
CRC_FIELD = struct.Struct("<I")
STAGING_CAPACITY = 168 * 1024


def git_output(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args]).strip()


def package(image, built_at, output, repo, max_size, app=False):
    if not image:
        raise ValueError("Firmware image is empty")
    if len(image) + TRAILER_FIELDS.size + CRC_FIELD.size > max_size:
        raise ValueError(f"Firmware image and trailer exceed the {max_size}-byte partition")

    commit = bytes.fromhex(git_output(repo, "rev-parse", "HEAD").decode("ascii"))
    if len(commit) != 20:
        raise ValueError("The update trailer requires a Git SHA-1 commit")
    trailer = TRAILER_FIELDS.pack(
        built_at.year, built_at.month, built_at.day,
        built_at.hour, built_at.minute, built_at.second,
        commit, b"C3APP001" if app else bytes(8),
    )
    contents = image + trailer
    contents += CRC_FIELD.pack(zlib.crc32(contents))
    if not output.exists() or output.read_bytes() != contents:
        temporary = output.with_suffix(".tmp")
        temporary.write_bytes(contents)
        temporary.replace(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repo", required=True, type=Path)
    parser.add_argument("--objcopy", help="Convert the source ELF to raw firmware bytes before packaging")
    parser.add_argument("--max-size", type=lambda size: int(size, 0), default=STAGING_CAPACITY,
                        help="Maximum packaged size in bytes (default: 168 KiB)")
    parser.add_argument("--app", action="store_true", help="Mark as C3 application for staged installation")
    args = parser.parse_args()
    try:
        built_at = datetime.fromtimestamp(args.source.stat().st_mtime, timezone.utc)
        if args.objcopy:
            with TemporaryDirectory() as directory:
                raw = Path(directory) / "firmware.bin"
                subprocess.run([args.objcopy, "-O", "binary", args.source, raw], check=True)
                image = raw.read_bytes()
        else:
            image = args.source.read_bytes()
        package(image, built_at, args.output, args.repo, args.max_size, args.app)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Firmware packaging failed: {error}\n")


if __name__ == "__main__":
    main()

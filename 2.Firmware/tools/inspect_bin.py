"""Show the metadata and CRC32 status of a C3 firmware BIN."""

import argparse
from datetime import datetime, timedelta, timezone
from pathlib import Path
import zlib

from package_bin import CRC_FIELD, TRAILER_FIELDS


BEIJING_TIME = timezone(timedelta(hours=8))


def inspect(path):
    data = path.read_bytes()
    trailer_size = TRAILER_FIELDS.size + CRC_FIELD.size
    if len(data) <= trailer_size:
        raise ValueError("文件太短，无法包含 C3 固件尾部")

    offset = len(data) - trailer_size
    year, month, day, hour, minute, second, commit, reserved = TRAILER_FIELDS.unpack_from(data, offset)

    expected_crc, = CRC_FIELD.unpack_from(data, len(data) - CRC_FIELD.size)
    actual_crc = zlib.crc32(data[:-CRC_FIELD.size])
    try:
        built_at_utc = datetime(year, month, day, hour, minute, second, tzinfo=timezone.utc)
        built_at = built_at_utc.astimezone(BEIJING_TIME).strftime("%Y-%m-%d %H:%M:%S")
    except (ValueError, OverflowError):
        built_at = f"无效（{year}-{month}-{day} {hour}:{minute}:{second}）"
    print(f"构建时间         {built_at}")
    print(f"Git 提交         {commit.hex()}")
    print(f"镜像标记         {reserved.decode() if reserved == b'C3APP001' else reserved.hex(' ').upper()}")
    crc_matches = expected_crc == actual_crc
    crc_status = "校验通过" if crc_matches else "校验失败"
    print(f"CRC32            0x{expected_crc:08X}（{crc_status}）")
    return 0 if crc_matches else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin", type=Path, help="C3 固件 BIN 路径")
    args = parser.parse_args()
    try:
        return inspect(args.bin)
    except (OSError, ValueError) as error:
        parser.exit(1, f"读取失败：{error}\n")


if __name__ == "__main__":
    raise SystemExit(main())

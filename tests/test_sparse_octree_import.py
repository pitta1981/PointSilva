#!/usr/bin/env python3
"""Regression test: python3 tests/test_sparse_octree_import.py build/PointSilvaStudio"""

import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile


def create_las(path):
    count = 20_000
    header = bytearray(227)
    header[:4] = b"LASF"
    header[24:26] = bytes((1, 2))
    struct.pack_into("<HIIBHI", header, 94, 227, 227, 0, 0, 20, count)
    struct.pack_into("<I", header, 111, count)
    struct.pack_into("<3d", header, 131, 0.01, 0.01, 0.01)
    struct.pack_into("<6d", header, 179, 10.63, 0.0, 0.0, 0.0, 0.0, 0.0)
    records = bytearray()
    for i in range(count):
        x = (1000 if i % 2 else 0) + (i // 2) % 64
        records.extend(struct.pack("<iiiHBBbBH", x, 0, 0, i % 65536, 9, 2, 0, 0, 0))
    path.write_bytes(header + records)
    return bytes(records)


def run(executable, args, env):
    result = subprocess.run(
        [str(executable), *map(str, args)], env=env, text=True,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    )
    if result.returncode:
        raise AssertionError(f"exit {result.returncode}: {args}\n{result.stdout}")
    return result.stdout


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    executable = Path(sys.argv[1]).resolve()
    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["OMP_NUM_THREADS"] = "4"
    env.pop("OOC_BUILD_MEM_BUDGET_MB", None)
    env.pop("OOC_BUILD_NO_PRESCAN", None)
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        source = root / "sparse.las"
        records = create_las(source)
        for mode in ("memory", "streaming", "streaming-budget", "streaming-no-prescan"):
            output = root / f"{mode}.ooc"
            exported = root / f"{mode}.las"
            mode_env = env.copy()
            options = []
            if mode != "memory":
                options.append("--streaming")
            if mode in ("streaming-budget", "streaming-no-prescan"):
                mode_env["OOC_BUILD_MEM_BUDGET_MB"] = "1"
            if mode == "streaming-no-prescan":
                mode_env["OOC_BUILD_NO_PRESCAN"] = "1"
            output_log = run(executable, [
                "--import", source, output, "--internal-max", "10",
                "--leaf-max", "100", "--max-level", "10",
                "--preserve-order", *options,
            ], mode_env)
            if mode in ("streaming-budget", "streaming-no-prescan"):
                match = re.search(r"(\d+) pieces under (\d+) virtual nodes", output_log)
                assert match and int(match.group(1)) > 1 and int(match.group(2)) > 0, output_log
            run(executable, ["--export", output, exported], mode_env)
            data = exported.read_bytes()
            offset = struct.unpack_from("<I", data, 96)[0]
            assert data[offset:] == records, f"{mode}: exported records differ"
            print(f"{mode}: all {len(records) // 20} records preserved")


if __name__ == "__main__":
    main()

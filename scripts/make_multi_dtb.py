#!/usr/bin/env python3
"""Build multi-board-id DTB image for Samsung Galaxy A9 2018 (SM-A920F / a9y18qlte)."""

import os
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
DTB_SRC = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    REPO_ROOT, "arch/arm64/boot/dts/qcom/sdm660-samsung-a9y18qlte.dtb"
)
OUT_MULTI = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
    REPO_ROOT, "arch/arm64/boot/dts/qcom/sdm660-samsung-a9y18qlte-multi.dtb"
)
BOARD_REVS = [1, 2, 3, 6, 4, 5]


def main() -> int:
    if not os.path.exists(DTB_SRC):
        print(f"Error: {DTB_SRC} not found", file=sys.stderr)
        return 1

    res = subprocess.run(["dtc", "-I", "dtb", "-O", "dts", DTB_SRC], capture_output=True, text=True)
    if res.returncode != 0:
        print(f"dtc decompile error: {res.stderr}", file=sys.stderr)
        return 1

    base_dts = res.stdout
    dtb_blobs = []
    with tempfile.TemporaryDirectory() as tmpdir:
        for rev in BOARD_REVS:
            mod_dts = base_dts.replace("qcom,board-id = <0x08 0x06>;", f"qcom,board-id = <0x08 0x0{rev}>;")
            dts_path = os.path.join(tmpdir, f"a9_rev{rev}.dts")
            dtb_path = os.path.join(tmpdir, f"a9_rev{rev}.dtb")
            with open(dts_path, "w") as f:
                f.write(mod_dts)
            comp = subprocess.run(["dtc", "-I", "dts", "-O", "dtb", "-o", dtb_path, dts_path], capture_output=True)
            if comp.returncode != 0:
                print(f"Error compiling rev {rev}: {comp.stderr.decode()}", file=sys.stderr)
                return 1
            with open(dtb_path, "rb") as f:
                data = f.read()
            print(f"Compiled rev 0x{rev:02x}: {len(data)} bytes")
            dtb_blobs.append(data)

    multi_dtb = b"".join(dtb_blobs)
    with open(OUT_MULTI, "wb") as f:
        f.write(multi_dtb)
    print(f"Created {OUT_MULTI} ({len(multi_dtb)} bytes, {len(BOARD_REVS)} board revs)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

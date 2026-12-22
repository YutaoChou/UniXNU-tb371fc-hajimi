#!/usr/bin/env python3
"""Build and ad-hoc sign the TB371FC iPadOS 17.7.11 (21H461) Bluetooth userspace runtime.

  build-tb371-bluetooth-runtime.py --os-root <mounted-21H461-dmg> --out <outdir>

Produces:
  OUTDIR/bluetooth-lib/QcaBTType0.dylib
  OUTDIR/bluetooth-bin/BlueTool
  OUTDIR/bluetooth-bin/bluetoothd
  OUTDIR/bluetooth-bin/QcaBluetooth.runtime
  OUTDIR/trust.json  (3 CDHashes for owner-trust.bundle)
  OUTDIR/report.json
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import plistlib
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def codesign_info(path: Path) -> dict:
    subprocess.run(["codesign", "--verify", "--strict", str(path)], check=True)
    detail = subprocess.run(
        ["codesign", "--display", "--verbose=4", str(path)],
        capture_output=True,
        text=True,
        check=True,
    ).stderr
    cd = re.search(r"^CDHash=([0-9a-f]{40})$", detail, re.M)
    ident = re.search(r"^Identifier=(.+)$", detail, re.M)
    if not cd or not ident:
        raise SystemExit(f"Failed to parse codesign output for {path}:\n{detail}")
    return {"cdhash": cd.group(1), "identifier": ident.group(1)}


def read_entitlements(path: Path) -> dict:
    res = subprocess.run(
        ["codesign", "--display", "--entitlements", ":-", str(path)],
        capture_output=True,
        check=True,
    )
    return plistlib.loads(res.stdout)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--os-root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()

    os_root = args.os_root.resolve()
    out = args.out.resolve()
    bt_lib = out / "bluetooth-lib"
    bt_bin = out / "bluetooth-bin"
    bt_lib.mkdir(parents=True, exist_ok=True)
    bt_bin.mkdir(parents=True, exist_ok=True)

    ios_sdk = subprocess.check_output(
        ["xcrun", "--sdk", "iphoneos", "--show-sdk-path"], text=True
    ).strip()

    # 1. Compile and sign QcaBTType0.dylib (non-PAC arm64, 4 KiB page alignment)
    dylib_src = ROOT / "userland/bluetooth/Tb371BTType0.c"
    dylib_out = bt_lib / "QcaBTType0.dylib"
    subprocess.run(
        [
            "xcrun", "--sdk", "iphoneos", "clang",
            "-target", "arm64-apple-ios17.0",
            "-isysroot", ios_sdk,
            "-dynamiclib",
            "-install_name", "/usr/lib/QcaBTType0.dylib",
            "-Wl,-segalign,0x1000",
            "-O2", "-g0",
            "-Wall", "-Wextra", "-Werror",
            "-fvisibility=hidden",
            "-fstack-protector-strong",
            str(dylib_src),
            "-o", str(dylib_out),
        ],
        check=True,
    )
    dylib_out.chmod(0o755)
    subprocess.run(
        [
            "codesign", "--force", "--sign", "-",
            "--pagesize", "4096",
            "--identifier", "org.unixnu.tb371.QcaBTType0",
            str(dylib_out),
        ],
        check=True,
    )
    dylib_sig = codesign_info(dylib_out)
    print(f"Built QcaBTType0.dylib: {dylib_out.stat().st_size} B, CDHash={dylib_sig['cdhash']}")

    # 2. Compile and sign BlueTool (non-PAC arm64, 4 KiB page alignment, no restrictive sandbox profile)
    bt_src = ROOT / "userland/bluetooth/Tb371BlueTool.c"
    bt_out = bt_bin / "BlueTool"
    subprocess.run(
        [
            "xcrun", "--sdk", "iphoneos", "clang",
            "-target", "arm64-apple-ios17.0",
            "-isysroot", ios_sdk,
            "-Wl,-segalign,0x1000",
            "-O2", "-g0",
            "-Wall", "-Wextra", "-Werror",
            "-fblocks",
            "-fstack-protector-strong",
            str(bt_src),
            "-o", str(bt_out),
        ],
        check=True,
    )
    bt_out.chmod(0o755)
    bt_ent = out / "BlueTool.entitlements.plist"
    bt_ent.write_bytes(
        plistlib.dumps(
            {
                "com.apple.private.security.no-container": True,
                "com.apple.bluetooth.control": True,
            }
        )
    )
    subprocess.run(
        [
            "codesign", "--force", "--sign", "-",
            "--pagesize", "4096",
            "--identifier", "com.apple.BlueTool",
            "--entitlements", str(bt_ent),
            str(bt_out),
        ],
        check=True,
    )
    bt_sig = codesign_info(bt_out)
    print(f"Built BlueTool: {bt_out.stat().st_size} B, CDHash={bt_sig['cdhash']}")

    # 3. Patch and ad-hoc re-sign 21H461 /usr/sbin/bluetoothd preserving exact identifier & entitlements
    orig_btd = os_root / "usr/sbin/bluetoothd"
    if not orig_btd.is_file():
        raise SystemExit(f"Missing {orig_btd}")
    orig_ent = read_entitlements(orig_btd)
    orig_sig = codesign_info(orig_btd)

    spec = importlib.util.spec_from_file_location(
        "patch_btd", ROOT / "scripts/patch-tb371-bluetoothd-ios17.py"
    )
    patcher = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(patcher)

    patched_bytes, patch_info = patcher.patch(orig_btd.read_bytes())
    btd_out = bt_bin / "bluetoothd"
    btd_out.write_bytes(patched_bytes)
    btd_out.chmod(0o755)
    subprocess.run(
        [
            "codesign", "--force", "--sign", "-",
            "--pagesize", "4096",
            "--preserve-metadata=identifier,entitlements,flags",
            str(btd_out),
        ],
        check=True,
    )
    btd_sig = codesign_info(btd_out)
    new_ent = read_entitlements(btd_out)
    if new_ent != orig_ent:
        raise SystemExit("Patched bluetoothd entitlements changed after re-signing!")
    if btd_sig["identifier"] != orig_sig["identifier"]:
        raise SystemExit(f"Patched bluetoothd identifier changed: {btd_sig['identifier']}")
    if btd_out.read_bytes().count(b"/usr/lib/QcaBTType0.dylib\0") != 1:
        raise SystemExit("LC_LOAD_DYLIB /usr/lib/QcaBTType0.dylib missing after re-signing!")
    print(
        f"Patched bluetoothd: {btd_out.stat().st_size} B, CDHash={btd_sig['cdhash']}, "
        f"entitlements={len(new_ent)} preserved"
    )

    # 4. Write runtime marker checked by kern_exec.c union mount
    marker = bt_bin / "QcaBluetooth.runtime"
    marker.write_text(
        f"target=ipados-17.7.11-21H461-arm64\n"
        f"bluetoothd={btd_sig['cdhash']}\n"
        f"BlueTool={bt_sig['cdhash']}\n"
        f"QcaBTType0={dylib_sig['cdhash']}\n",
        encoding="utf-8",
    )
    marker.chmod(0o644)

    trust = {
        "target": "ipados-17.7.11-21H461-arm64",
        "cdhashes": [
            dylib_sig["cdhash"],
            bt_sig["cdhash"],
            btd_sig["cdhash"],
        ],
        "files": {
            "bluetooth-lib/QcaBTType0.dylib": dylib_sig,
            "bluetooth-bin/BlueTool": bt_sig,
            "bluetooth-bin/bluetoothd": btd_sig,
        },
    }
    (out / "trust.json").write_text(json.dumps(trust, indent=2) + "\n", encoding="utf-8")

    report = {
        "built": True,
        "target": "arm64-apple-ios17.0",
        "entitlements_preserved": len(new_ent),
        "patch": patch_info,
        "files": {
            "bluetooth-lib/QcaBTType0.dylib": {
                **dylib_sig,
                "bytes": dylib_out.stat().st_size,
                "sha256": hashlib.sha256(dylib_out.read_bytes()).hexdigest(),
            },
            "bluetooth-bin/BlueTool": {
                **bt_sig,
                "bytes": bt_out.stat().st_size,
                "sha256": hashlib.sha256(bt_out.read_bytes()).hexdigest(),
            },
            "bluetooth-bin/bluetoothd": {
                **btd_sig,
                "bytes": btd_out.stat().st_size,
                "sha256": hashlib.sha256(btd_out.read_bytes()).hexdigest(),
            },
        },
    }
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    bt_ent.unlink(missing_ok=True)
    print(f"SUCCESS: wrote Bluetooth runtime and trust.json to {out}")


if __name__ == "__main__":
    main()

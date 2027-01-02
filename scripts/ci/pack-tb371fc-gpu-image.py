#!/usr/bin/env python3
"""Pack a TB371FC boot.img with the GPU addon and the wireless, audio and AppSync runtime pieces.

The kernel, the Data seed and the base images come out of the `package` workflow (Codemagic or
GitHub). That workflow does not pack the GPU addon or the runtime pieces, so this script assembles
them the way the earlier combined images were made, with the core's own tools:

  1. owner trust bundle = stock 21H461 trust bundle + one module for the GPU addon (its trust.json)
     + one module per runtime (each trust_cdhashes / cdhashes list), through
     scripts/trust-append-module.py;
  2. combined addon = gpuaddon.bin + the runtime directories below their /private/var/ngpu names,
     in the NGPUADD2 layout of scripts/make-gpu-addon.py;
  3. `./unixnu build payload` with the kernel arguments combined-25 ran with (no fb-pipe) and an
     optional extra boot-menu entry; then the boot image of that package run with its payload section
     replaced (the kernel section with BootShim, UEFI and the device tree is kept as it was).

Runtime directories only mount when their boot argument is set (tb371-wifi-svc=1, tb371-audio-hal=1,
tb371-bt-runtime=1, appsync=1), so packing them costs nothing until they are asked for.

usage: pack-tb371fc-gpu-image.py --core ../UniXNU-07f0916 --device . --kernel kernel.macho \\
        --data-ramdisk data-21H461.dbr --addon gpuaddon-with-daemon.bin --trust-json trust.json \\
        --orig-trust trust-21H461.bin --base-boot boot.img --chip-id-file id.txt --out ../images/sync \\
        --runtime-dir bluetooth-bin=$BT/bluetooth-bin --runtime-trust $BT/trust.json \\
        --menu-extra 'appsync|iPadOS 17 with AppSync|appsync=1'
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

# Default menu entry as flashed on 2027-01-02 (sync-46): the 2026-12-27 GPU desktop plus the
# 120 Hz refresh properties (sync-38) and the KTZ8866 backlight (sync-43).
KERNEL_ARGS = [
    "serial=3", "j716f-earlylog=1", "j716f-r41-continue=1", "j716f-skip-setup=1", "j716f-usb=1",
    "j716f-gpu=11", "j716f-gpu-metal=1", "gpu-addon=1", "smp=1", "armcpu-spi-ipi=1",
    "armcpu-self-ipi=1", "armcpu-edge=1", "cpufreq=3", "data-reset=1", "data-fua=1",
    "-apfs_shared_datavolume", "-no_slto_panic", "offline-mobile-graphics-load=1",
    "offline-legacy-register=1", "offline-legacy-gop=1", "offline-legacy-unit-scale=2",
    "offline-legacy-pm=1", "offline-legacy-validate=1", "offline-legacy-transfer=1",
    "offline-legacy-cpu-present=1", "offline-legacy-phase=4", "offline-key-events=1", "aks=1",
    "offline-hid-input=1", "offline-hid-home=1", "touch-hid=1", "j716f-buttons=1", "fb-gpu=1",
    "tb371fc-touch=1", "j716f-gpu-bw=1", "j716f-battery=3", "aks-sls=3", "dpu-scanout=2",
    "no-lc=1", "tb371-adsp=2", "tb371-audio-hal=1", "tb371-audio=2",
    "tb371-wifi-svc=1", "tb371-wifi=6",
    "vsync=120", "vsync-fixed=1", "gop-refresh-props=1", "tb371-backlight=1",
]
OUT_REL = Path("out/j716f/ipados-17.7.11-21H461/j716f")


def load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cdhashes_of(trust_file: Path) -> list[str]:
    d = json.loads(trust_file.read_text(encoding="utf-8"))
    for key in ("trust_cdhashes", "cdhashes"):
        if isinstance(d.get(key), list) and d[key]:
            return [h.lower() for h in d[key]]
    if isinstance(d.get("cdhash"), str):
        return [d["cdhash"].lower()]
    raise SystemExit(f"{trust_file}: no cdhash list")


def macho_cdhash(path: Path) -> str | None:
    """CDHash of a signed Mach-O as macOS codesign reads it (the SHA-256 code directory hash cut to 20
    bytes); None when the file carries no signature codesign can read."""
    r = subprocess.run(["codesign", "-d", "--verbose=4", str(path)], capture_output=True, text=True)
    import re
    m = re.search(r"^(?:Candidate)?CDHash(?: sha256)?=([0-9a-f]{40,64})$", r.stderr, re.M)
    return m.group(1).lower() if m else None


def verify_runtime(dir_arg: str, trust_file: Path) -> None:
    """The signed binaries of a runtime directory must carry the CDHashes its trust manifest lists."""
    report = trust_file.parent / "report.json"
    expected = {}
    if report.is_file():
        r = json.loads(report.read_text(encoding="utf-8"))
        for path, info in (r.get("files") or {}).items():
            if isinstance(info, dict) and info.get("cdhash"):
                expected[path] = info["cdhash"].lower()
        ex = r.get("executable_cdhash")
        if ex and not expected:
            for path in (r.get("addon_files") or {}):
                if path.endswith("unixnu-wpa_supplicant"):
                    expected[path] = ex.lower()
    name, local = dir_arg.split("=", 1)[0], Path(dir_arg.split("=", 1)[1].rstrip("/"))
    checked = 0
    for rel, want in expected.items():
        top, _, rest = rel.partition("/")
        if top != name:
            continue
        f = local / rest if rest else local
        if not f.is_file():
            raise SystemExit(f"{trust_file}: {rel} is not in {local}")
        got = macho_cdhash(f)
        if got != want:
            raise SystemExit(f"cdhash mismatch for {f}: file {got}, manifest {want}")
        checked += 1
        print(f"RUNTIME_CDHASH_OK {rel}")

def add_dir(files: list, name: str, local: Path, force_mode: int | None) -> int:
    names = {f[0] for f in files}
    added = 0
    for p in sorted(x for x in local.rglob("*") if x.is_file() and not x.name.startswith(".")):
        entry = f"{name}/{p.relative_to(local).as_posix()}"
        if entry in names:
            raise SystemExit(f"duplicate addon path {entry}")
        mode = force_mode if force_mode is not None else (0o755 if os.access(p, os.X_OK) else 0o644)
        files.append((entry, mode, p.read_bytes()))
        names.add(entry)
        added += 1
    return added


def rebuild_bootimg(base: Path, payload: Path, mkbootimg: Path, work: Path) -> tuple[Path, dict]:
    """The boot image of the package run, with its ramdisk (the FAT payload) replaced.

    Building one from scratch needs the UEFI checkout's tools; the kernel section (gzip of BootShim and
    firmware, the device tree appended) and the v2 DTB section of the package run's image are reused as
    they are, so the result differs from that image in the payload section only."""
    data = base.read_bytes()
    if data[:8] != b"ANDROID!":
        raise SystemExit(f"{base}: not an Android boot image")
    kernel_size, _, ramdisk_size, _, second_size = struct.unpack_from("<IIIII", data, 8)  # sizes and addresses alternate
    page, version = struct.unpack_from("<II", data, 36)
    if version != 2:
        raise SystemExit(f"{base}: header version {version}, expected 2")
    dtb_size, = struct.unpack_from("<I", data, 1648)
    align = lambda n: (n + page - 1) // page * page
    kernel_at = page
    ramdisk_at = align(kernel_at + kernel_size)
    second_at = align(ramdisk_at + ramdisk_size)
    dtb_at = align(second_at + second_size)
    tree = data[dtb_at:dtb_at + dtb_size]
    if len(tree) != dtb_size or tree[:4] != b"\xd0\x0d\xfe\xed":
        raise SystemExit(f"{base}: DTB section not found at {dtb_at}")
    work.mkdir(parents=True, exist_ok=True)
    kernel, dtb, out = work / "Image.gz-dtb", work / "device.dtb", work / "boot.img"
    kernel.write_bytes(data[kernel_at:kernel_at + kernel_size])
    dtb.write_bytes(tree)
    # The load addresses come from the package run's header (the core takes them from the UEFI config's
    # boot_image table), so nothing in the header changes but the id.
    kernel_addr, = struct.unpack_from("<I", data, 12)
    ramdisk_addr, = struct.unpack_from("<I", data, 20)
    tags_addr, = struct.unpack_from("<I", data, 32)
    dtb_addr, = struct.unpack_from("<Q", data, 1652)
    cmd = [sys.executable, str(mkbootimg), "--kernel", str(kernel), "--ramdisk", str(payload), "--dtb", str(dtb),
           "-o", str(out), "--header_version", str(version), "--pagesize", str(page), "--base", "0",
           "--kernel_offset", hex(kernel_addr), "--ramdisk_offset", hex(ramdisk_addr),
           "--tags_offset", hex(tags_addr), "--dtb_offset", hex(dtb_addr)]
    subprocess.run(cmd, check=True)
    new = out.read_bytes()
    nk, _, nr, _, ns = struct.unpack_from("<IIIII", new, 8)
    n_dtb_size, = struct.unpack_from("<I", new, 1648)
    checks = {
        "kernel section": new[page:page + nk] == data[kernel_at:kernel_at + kernel_size],
        "ramdisk is the payload": new[align(page + nk):align(page + nk) + nr] == payload.read_bytes(),
        "DTB section": new[align(align(page + nk) + nr + ns):][:n_dtb_size] == tree,
        "header (but the id)": new[:576] == data[:576] and new[608:1632] == data[608:1632],
    }
    bad = [k for k, ok in checks.items() if not ok]
    if bad:
        raise SystemExit(f"rebuilt boot image differs in: {bad}")
    return out, {"kernel_bytes": nk, "ramdisk_bytes": nr, "dtb_bytes": n_dtb_size, "bytes": len(new)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--core", type=Path, required=True, help="pinned UniXNU core with the device patches applied")
    ap.add_argument("--device", type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument("--kernel", type=Path, required=True)
    ap.add_argument("--data-ramdisk", type=Path, required=True, help="data-21H461.dbr built with that kernel")
    ap.add_argument("--addon", type=Path, required=True, help="NGPUADD2 gpuaddon.bin")
    ap.add_argument("--trust-json", type=Path, required=True, help="trust.json shipped with the addon")
    ap.add_argument("--orig-trust", type=Path, required=True, help="stock 21H461 trust bundle")
    ap.add_argument("--base-boot", type=Path, required=True,
                    help="boot.img of the package workflow run that built --kernel: its kernel section (BootShim + UEFI + tree) "
                         "and DTB section are kept, only the ramdisk (the payload) is replaced")
    ap.add_argument("--mkbootimg", type=Path, default=None,
                    help="Resources/Scripts/mkbootimg.py of the uefi checkout (default: next to --core)")
    ap.add_argument("--chip-id-file", type=Path, default=None)
    ap.add_argument("--extra-arg", action="append", default=[],
                    help="kernel boot-arg appended to the defaults; a default with the same key is replaced")
    ap.add_argument("--allow-unpinned-trust", action="store_true",
                    help="pack even when --orig-trust is not the pinned stock 21H461 bundle")
    ap.add_argument("--runtime-dir", action="append", default=[], metavar="NAME=PATH[:MODE]",
                    help="add PATH's files below NAME/ in the addon; MODE=0644 forces non-executable")
    ap.add_argument("--runtime-trust", action="append", default=[], type=Path, metavar="JSON",
                    help="runtime trust.json (or report.json) whose CDHashes get one more trust module")
    ap.add_argument("--menu-extra", action="append", default=[], metavar="ID|TITLE|ARGS",
                    help="one more boot-menu entry with ARGS appended to the kernel arguments")
    ap.add_argument("--menu-timeout", type=int, metavar="SEC",
                    help="boot-menu countdown before the default entry (the package payload waits for a key: -1)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)

    core, dev, out = a.core.resolve(), a.device.resolve(), a.out.resolve()
    mkbootimg = a.mkbootimg or core.parent / "uefi-j716f/Resources/Scripts/mkbootimg.py"
    for p in (core / "unixnu", core / "scripts/trust-append-module.py", mkbootimg, a.base_boot, a.kernel,
              a.data_ramdisk, a.addon, a.trust_json, a.orig_trust):
        if not p.is_file():
            raise SystemExit(f"missing: {p}")
    helpers = load("pack_j716f_gpu_addon", dev / "scripts/pack-j716f-gpu-addon.py")
    addon_tool = load("addon_add_dir", core / "scripts/addon-add-dir.py")

    # 1. trust: stock + GPU addon module, then one module per runtime.
    stock_ok = sha256(a.orig_trust) == helpers.STOCK_21H461_TRUST_SHA256
    bundle = helpers.build_owner_trust_bundle(
        a.orig_trust.read_bytes(), json.loads(a.trust_json.read_text(encoding="utf-8")),
        expected_orig_sha256=helpers.STOCK_21H461_TRUST_SHA256 if stock_ok else None)
    if not stock_ok and not a.allow_unpinned_trust:
        raise SystemExit("--orig-trust is not the pinned stock 21H461 bundle (sha256 differs from board.toml); "
                         "pass --allow-unpinned-trust to pack anyway")
    modules = []
    for tf in a.runtime_trust:
        for d in a.runtime_dir:
            verify_runtime(d, tf)
        modules.append((tf, cdhashes_of(tf)))

    # 2. combined addon.
    files = addon_tool.read(a.addon)
    for d in a.runtime_dir:
        name, rest = d.split("=", 1)
        path, _, mode_text = rest.partition(":")
        if not any(p.is_file() for p in Path(path).rglob("*")):
            raise SystemExit(f"runtime directory {path} is empty or missing")
        n = add_dir(files, name, Path(path), int(mode_text, 8) if mode_text else None)
        print(f"RUNTIME_DIR {name} <- {path} ({n} files)")

    # --extra-arg replaces a default with the same key instead of duplicating it
    extra_keys = {kv.split("=", 1)[0] for kv in a.extra_arg}
    kernel_args = [k for k in KERNEL_ARGS if k.split("=", 1)[0] not in extra_keys] + a.extra_arg
    # The kernel embeds the Data volume UUID it was built with; a seed from another run is not found at boot
    seed_meta = a.data_ramdisk.with_suffix(".json")
    if seed_meta.is_file():
        uuid = json.loads(seed_meta.read_text(encoding="utf-8")).get("data_volume_uuid")
        if uuid and uuid.encode("ascii") not in a.kernel.read_bytes():
            raise SystemExit(f"--kernel and --data-ramdisk come from different builds: {uuid} is not in {a.kernel}")
    kernel_bytes, data_bytes = a.kernel.stat().st_size, a.data_ramdisk.stat().st_size
    print(f"KERNEL_SHA256 {sha256(a.kernel)} bytes={kernel_bytes}")
    print(f"COMBINED_ADDON files={len(files)}")
    print(f"KERNEL_ARGS {' '.join(kernel_args)}")
    if a.dry_run:
        return 0

    # The core's tools start `python3` themselves and need 3.11+ (tomllib): run everything with this
    # interpreter and put its directory first on PATH.
    env = dict(os.environ)
    env["PATH"] = f"{Path(sys.executable).parent}{os.pathsep}{env.get('PATH', '')}"
    if a.chip_id_file is not None:
        env["UNIXNU_UNIQUE_CHIP_ID"] = a.chip_id_file.read_text(encoding="utf-8").strip()
    if not env.get("UNIXNU_UNIQUE_CHIP_ID"):
        raise SystemExit("UNIXNU_UNIQUE_CHIP_ID not set (pass --chip-id-file)")

    out.mkdir(parents=True, exist_ok=True)
    trust = out / "owner-trust.bundle"
    trust.write_bytes(bundle)
    for tf, hs in modules:
        tmp = out / "owner-trust.next"
        subprocess.run([sys.executable, str(core / "scripts/trust-append-module.py"), str(trust), str(tmp), *hs], check=True)
        tmp.replace(trust)
        print(f"TRUST_MODULE +{len(hs)} CDHashes from {tf.name}")
    addon_out = out / "gpuaddon-combined.bin"
    addon_tool.write(addon_out, files)
    print(f"OWNER_TRUST_BYTES {trust.stat().st_size} sha256={sha256(trust)}")

    # The payload step reads the configuration the package workflow selected (configs/j716f_defconfig
    # -> out/.../.config) and the IPSW pieces `unixnu ipsw fetch` keeps under out/ipsw.
    subprocess.run([sys.executable, "./unixnu", "defconfig", "j716f_defconfig", "-D", str(dev)], cwd=core, env=env, check=True)
    kernel_out = core / OUT_REL / "kernel/kernel.macho"
    kernel_out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(a.kernel, kernel_out)
    cmd_payload = [sys.executable, "./unixnu", "build", "payload", "-D", str(dev), "--kernel", str(a.kernel.resolve()),
                   "--trust-cache", str(a.orig_trust.resolve()), "--owner-trust-cache", str(trust),
                   "--data-ramdisk", str(a.data_ramdisk.resolve()), "--gpu-addon", str(addon_out)]
    for arg in kernel_args:  # the = form: an argument that starts with "-" would read as an option
        cmd_payload += [f"--kernel-arg={arg}"]
    subprocess.run(cmd_payload, cwd=core, env=env, check=True)

    # 3. boot-menu edits (countdown, extra entries), written into the payload FAT volume before bootimg packs it.
    payload_img = core / OUT_REL / "payload/payload.img"
    toml = "::/EFI/UniXNU/unixnu.toml"

    def read_menu():
        return subprocess.run(["mtype", "-i", str(payload_img), toml], check=True, capture_output=True).stdout.decode()

    def write_menu(text):
        tmp = out / "unixnu.toml"
        tmp.write_text(text, encoding="utf-8")
        subprocess.run(["mcopy", "-o", "-i", str(payload_img), str(tmp), toml], check=True)

    if a.menu_timeout is not None:
        current, replaced = re.subn(r"(?m)^timeout = -?\d+$", f"timeout = {a.menu_timeout}", read_menu())
        if replaced != 1:
            raise SystemExit("unixnu.toml: expected exactly one boot timeout line")
        write_menu(current)
        print(f"MENU_TIMEOUT {a.menu_timeout}s")
    for spec in a.menu_extra:
        entry_id, title, extra = spec.split("|", 2)
        current = read_menu()
        if f'id = "{entry_id}"' in current:
            raise SystemExit(f"boot entry {entry_id} already exists")
        base_args = next(l for l in current.splitlines() if l.startswith("args = "))
        block = (f'[[entry]]\nid = "{entry_id}"\ntitle = "{title}"\ntype = "xnu"\npath = "Payloads/kernel.macho"\n'
                 + (next((l + "\n" for l in current.splitlines() if l.startswith("initrd = ")), ""))
                 + base_args[:-1] + " " + extra + '"\n')  # drop the closing quote, keep the last argument whole
        anchor = '[[entry]]\nid = "reset"'
        if anchor not in current:
            raise SystemExit("unixnu.toml has no reset entry to insert before")
        write_menu(current.replace(anchor, block + anchor, 1))
        print(f"MENU_ENTRY {entry_id} '{title}' +{extra}")
    boot, boot_parts = rebuild_bootimg(a.base_boot.resolve(), payload_img, mkbootimg, out / "bootimg")
    shutil.copy2(boot, out / "boot.img")
    shutil.copy2(payload_img, out / "payload.img")
    print(f"BOOTIMG rebuilt from {a.base_boot.name}: {boot_parts}")
    manifest = {"kernel_sha256": sha256(a.kernel), "addon_sha256": sha256(addon_out), "addon_files": len(files),
                "data_seed_sha256": sha256(a.data_ramdisk), "boot_sha256": sha256(out / "boot.img"),
                "boot_bytes": (out / "boot.img").stat().st_size, "kernel_args": kernel_args,
                "menu_extra": a.menu_extra}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"BOOT_IMG {out / 'boot.img'} {manifest['boot_bytes']} bytes")
    print(f"BOOT_SHA256 {manifest['boot_sha256']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

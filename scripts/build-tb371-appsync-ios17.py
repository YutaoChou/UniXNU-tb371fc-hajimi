#!/usr/bin/env python3
"""Build and ad-hoc sign the TB371FC iPadOS 17.7.11 (21H461, arm64) AppSync runtime
and LAN/local HTTP IPA installer daemon (unixnu-appinstd).

  build-tb371-appsync-ios17.py --os-root <mounted-21H461-dmg> --unixnu <UniXNU-dir> --out <outdir>

Produces:
  OUTDIR/appsync/lib/UniXNUAppSync.dylib
  OUTDIR/appsync/lib/libunixnu-ldid.dylib
  OUTDIR/appsync/libexec/installd
  OUTDIR/appsync/libexec/unixnu-appinst
  OUTDIR/appsync/libexec/unixnu-appinstd
  OUTDIR/appsync/libexec/appsync-licenses/...
  OUTDIR/appsync/helper/...   (com.apple.MobileInstallationHelperService.xpc)
  OUTDIR/appsync/coreservices/SpringBoard.app/...
  OUTDIR/wifi-xpc/launchd.plist + launchd.plist.sig (org.unixnu.wifi.supplicant + org.unixnu.appinstd)
  OUTDIR/trust.json           (all new/updated CDHashes for owner-trust.bundle)
  OUTDIR/report.json
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import importlib.util
import json
import os
import plistlib
import re
import shutil
import struct
import subprocess
import tarfile
import tempfile
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "userland/appsync"
DYLIB = "/usr/lib/UniXNUAppSync.dylib"
LDID_LIB = "libunixnu-ldid.dylib"
LDID_INSTALL_NAME = "/usr/lib/" + LDID_LIB
LDID_EXPORT = "_unixnu_ldid_sign_bundle"
TARGET = "arm64-apple-ios17.0"

HELPER = (
    "System/Library/PrivateFrameworks/MobileInstallation.framework/XPCServices/"
    "com.apple.MobileInstallationHelperService.xpc"
)
SPRINGBOARD = "System/Library/CoreServices/SpringBoard.app"
SPRINGBOARD_COPY = "coreservices/SpringBoard.app"

TARGETS = {
    "usr/libexec/installd": "libexec/installd",
    HELPER + "/com.apple.MobileInstallationHelperService": "helper/com.apple.MobileInstallationHelperService",
    SPRINGBOARD + "/SpringBoard": "coreservices/SpringBoard.app/SpringBoard",
}

OPENSSL_CONFIG = """my %targets = (
    "unixnu-ios17" => {
        inherit_from     => [ "ios-common" ],
        cflags           => add("-fno-common"),
        lib_cppflags     => add("-DL_ENDIAN"),
        bn_ops           => "SIXTY_FOUR_BIT_LONG RC4_CHAR",
    },
);
"""


def run(*args, capture=False, **kwargs):
    return subprocess.run(
        [str(a) for a in args],
        check=True,
        capture_output=capture,
        text=capture,
        **kwargs,
    )


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def codesign_details(path: Path) -> dict:
    res = run("codesign", "-d", "--verbose=4", path, capture=True).stderr
    cd = re.search(r"^CDHash=([0-9a-f]{40})$", res, re.M)
    ident = re.search(r"^Identifier=(.+)$", res, re.M)
    if not cd or not ident:
        raise ValueError(f"Failed to parse codesign output for {path}:\n{res}")
    return {"cdhash": cd.group(1), "identifier": ident.group(1)}


def read_entitlements(path: Path) -> dict:
    res = run("codesign", "-d", "--entitlements", ":-", path, capture=True).stdout
    return plistlib.loads(res.encode()) if res.strip() else {}


def adhoc_sign(path: Path, identifier: str | None = None, ent_file: Path | None = None):
    opts = ["--identifier", identifier] if identifier else ["--preserve-metadata=identifier,entitlements,flags"]
    if ent_file:
        opts += ["--entitlements", str(ent_file)]
    run(
        "codesign", "--force", "--sign", "-",
        "--pagesize", "4096",
        "--digest-algorithm", "sha256",
        *opts, path,
    )
    run("codesign", "--verify", "--strict", path)


def unpack_macho_ver(v: int) -> tuple[int, int, int]:
    return ((v >> 16) & 0xFFFF, (v >> 8) & 0xFF, v & 0xFF)


def fmt_macho_ver(t: tuple[int, int, int]) -> str:
    return f"{t[0]}.{t[1]}.{t[2]}"


def patch_macho_for_appsync(data: bytes, dylib_path: str) -> tuple[bytes, dict]:
    """Inject /usr/lib/UniXNUAppSync.dylib into a non-PAC arm64 MH_EXECUTE binary.

    Preferred path (zero structural change): replace LC_LOAD_DYLIB Foundation in-place
    (UniXNUAppSync.dylib re-exports Foundation).
    Fallback path (if a binary doesn't directly list Foundation): append LC_LOAD_DYLIB
    into verified zero slack space before the first section's file offset.
    """
    if len(data) < 32:
        raise ValueError("truncated Mach-O header")
    magic, cpu, subtype, kind, ncmds, sizeofcmds, flags, _ = struct.unpack_from("<8I", data, 0)
    if magic != 0xFEEDFACF or cpu != 0x0100000C or kind != 2:
        raise ValueError(f"unexpected Mach-O header: magic=0x{magic:x} cpu=0x{cpu:x} subtype=0x{subtype:x} kind={kind}")
    if (subtype & 0x00FFFFFF) not in (0, 1):
        raise ValueError(f"expected non-PAC arm64 subtype 0/1, got 0x{subtype:x}")

    end = 32 + sizeofcmds
    if end > len(data):
        raise ValueError("truncated load commands")

    foundation = b"/System/Library/Frameworks/Foundation.framework/Foundation"
    at = 32
    replacements = []
    min_sect_off = len(data)
    found_compat = (300, 0, 0)
    found_curr = (2400, 0, 0)

    for _ in range(ncmds):
        if at + 8 > end:
            raise ValueError("truncated load command")
        cmd, cmdsize = struct.unpack_from("<II", data, at)
        if cmdsize < 8 or (cmdsize % 8) != 0 or at + cmdsize > end:
            raise ValueError(f"invalid load command size {cmdsize} at {at}")
        if cmd == 0x19:  # LC_SEGMENT_64
            segname = data[at + 8 : at + 24].split(b"\0", 1)[0]
            nsects = struct.unpack_from("<I", data, at + 64)[0]
            s_at = at + 72
            for _ in range(nsects):
                s_off = struct.unpack_from("<I", data, s_at + 48)[0]
                if s_off > 0 and s_off < min_sect_off:
                    min_sect_off = s_off
                s_at += 80
            if segname == b"__TEXT" and nsects == 0:
                pass
        if cmd in (0xC, 0x80000018, 0x8000001F, 0x80000023):
            if cmdsize < 24:
                raise ValueError("truncated dylib command")
            name_off, _ts, cur_ver, compat_ver = struct.unpack_from("<4I", data, at + 8)
            if not (24 <= name_off < cmdsize):
                raise ValueError("invalid dylib name offset")
            dep = data[at + name_off : at + cmdsize].split(b"\0", 1)[0]
            if dep == dylib_path.encode():
                raise ValueError(f"dependency already present: {dylib_path}")
            if dep == foundation and cmd == 0xC:
                replacements.append((at + name_off, cmdsize - name_off))
                found_compat = unpack_macho_ver(compat_ver)
                found_curr = unpack_macho_ver(cur_ver)
        at += cmdsize

    if at != end:
        raise ValueError("load command walk mismatch")

    raw = dylib_path.encode() + b"\0"
    result = bytearray(data)
    if len(replacements) == 1:
        start, length = replacements[0]
        if len(raw) > length:
            raise ValueError("adapter path does not fit Foundation LC_LOAD_DYLIB slot")
        result[start : start + length] = raw.ljust(length, b"\0")
        return bytes(result), {
            "mode": "replace-foundation",
            "subtype": subtype,
            "foundation_compat": found_compat,
            "foundation_current": found_curr,
        }

    # Fallback: append LC_LOAD_DYLIB in header slack space without shifting any section.
    cmdsize = 24 + ((len(raw) + 7) & ~7)
    if end + cmdsize > min_sect_off:
        raise ValueError(f"no header slack for LC_LOAD_DYLIB: end={end} need={cmdsize} min_sect={min_sect_off}")
    if any(b != 0 for b in data[end : end + cmdsize]):
        raise ValueError("header slack space is not zero-filled")
    payload = struct.pack("<6I", 0xC, cmdsize, 24, 2, 0x00010000, 0x00010000) + raw.ljust(cmdsize - 24, b"\0")
    result[end : end + cmdsize] = payload
    struct.pack_into("<II", result, 16, ncmds + 1, sizeofcmds + cmdsize)
    return bytes(result), {
        "mode": "append-lc-load-dylib",
        "subtype": subtype,
        "foundation_compat": found_compat,
        "foundation_current": found_curr,
    }


def build_ldid_library(sdk: str, out_lib: Path, licenses_out: Path) -> dict:
    sources_meta = json.loads((SRC_DIR / "signer-sources.json").read_text())
    with tempfile.TemporaryDirectory(prefix="tb371-ldid-") as tmp:
        work = Path(tmp)
        archives = work / "archives"
        archives.mkdir()

        def fetch(item):
            name, rec = item
            dest = archives / (rec["directory"] + ".tar.gz")
            with urllib.request.urlopen(rec["url"], timeout=120) as resp:
                raw = resp.read()
            if hashlib.sha256(raw).hexdigest() != rec["sha256"]:
                raise ValueError(f"SHA256 mismatch for {name}")
            dest.write_bytes(raw)
            return name, dest

        with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
            fetched = dict(pool.map(fetch, sources_meta.items()))

        src_dirs = {}
        for name, arc in fetched.items():
            with tarfile.open(arc) as tf:
                tf.extractall(work, filter="data")
            src_dirs[name] = work / sources_meta[name]["directory"]

        flags = ["-target", TARGET, "-isysroot", sdk, "-O2"]

        # 1. OpenSSL libcrypto.a (arm64-apple-ios17.0)
        crypto_dir = work / "crypto-build"
        crypto_dir.mkdir()
        cfg = crypto_dir / "unixnu-ios17.conf"
        cfg.write_text(OPENSSL_CONFIG)
        env = dict(
            os.environ,
            CC="xcrun clang",
            CFLAGS=" ".join(flags),
            AR="xcrun ar",
            RANLIB="xcrun ranlib",
        )
        run(
            "perl", src_dirs["openssl"] / "Configure",
            "--config=" + str(cfg), "unixnu-ios17",
            "no-shared", "no-tests", "no-apps", "no-asm", "no-module", "no-engine",
            "--prefix=" + str(crypto_dir / "install"),
            cwd=crypto_dir, env=env,
        )
        run("make", f"-j{min(os.cpu_count() or 4, 8)}", "build_libs", cwd=crypto_dir, env=env)
        crypto_inc = work / "crypto-inc"
        shutil.copytree(src_dirs["openssl"] / "include", crypto_inc, dirs_exist_ok=True)
        shutil.copytree(crypto_dir / "include", crypto_inc, dirs_exist_ok=True)
        libcrypto = crypto_dir / "libcrypto.a"

        # 2. libplist.a (arm64-apple-ios17.0)
        plist = src_dirs["libplist"]
        (work / "config.h").write_text(
            "\n".join(
                "#define " + n + " 1"
                for n in (
                    "HAVE_STRDUP", "HAVE_STRNDUP", "HAVE_STRERROR", "HAVE_GMTIME_R",
                    "HAVE_LOCALTIME_R", "HAVE_TIMEGM", "HAVE_STRPTIME", "HAVE_MEMMEM",
                    "HAVE_TM_TM_GMTOFF", "HAVE_TM_TM_ZONE", "__LITTLE_ENDIAN__",
                )
            )
            + '\n#define PACKAGE_VERSION "2.7.0"\n'
        )
        plist_objs = []
        for cfile in sorted((plist / "src").glob("*.c")) + sorted((plist / "libcnary").glob("*.c")):
            obj = work / (cfile.stem + ".o")
            run(
                "xcrun", "clang", *flags, "-DHAVE_CONFIG_H", "-DLIBPLIST_STATIC",
                "-I", work, "-I", plist / "include", "-I", plist / "src",
                "-I", plist / "libcnary/include",
                "-c", cfile, "-o", obj,
            )
            plist_objs.append(obj)
        libplist = work / "libplist.a"
        run("xcrun", "ar", "rcs", libplist, *plist_objs)

        # 3. Procursus ldid + ldid-adhoc.patch -> libunixnu-ldid.dylib (4 KiB segalign)
        ldid = src_dirs["ldid"]
        run("patch", "-p1", "-i", SRC_DIR / "ldid-adhoc.patch", cwd=ldid)
        ldid_obj = work / "ldid-library.o"
        run(
            "xcrun", "clang++", *flags, "-std=c++11", "-fvisibility=hidden",
            '-DLDID_VERSION="UniXNU-af86971"',
            "-I", ldid, "-I", crypto_inc, "-I", plist / "include",
            "-c", SRC_DIR / "ldid-library.cpp", "-o", ldid_obj,
        )
        out_lib.parent.mkdir(parents=True, exist_ok=True)
        run(
            "xcrun", "clang++", *flags, "-dynamiclib",
            "-Wl,-segalign,0x1000",
            ldid_obj, libcrypto, libplist,
            "-install_name", LDID_INSTALL_NAME,
            "-Wl,-exported_symbol," + LDID_EXPORT,
            "-Wl,-dead_strip",
            "-o", out_lib,
        )
        exported = run("xcrun", "nm", "-gU", "-j", out_lib, capture=True).stdout.split()
        if exported != [LDID_EXPORT]:
            raise ValueError(f"libunixnu-ldid exports unexpected symbols: {exported}")
        out_lib.chmod(0o755)
        adhoc_sign(out_lib, "org.unixnu.ldid")

        licenses_out.mkdir(parents=True, exist_ok=True)
        shutil.copy2(SRC_DIR / "LICENSE", licenses_out / "appsync-LICENSE")
        for name, candidates in {
            "ldid": ["COPYING", "LICENSE"],
            "openssl": ["LICENSE.txt"],
            "libplist": ["COPYING.LESSER", "COPYING"],
        }.items():
            for fn in candidates:
                src = src_dirs[name] / fn
                if src.is_file():
                    shutil.copy2(src, licenses_out / f"{name}-{fn}")

        return {
            "library": LDID_INSTALL_NAME,
            "export": LDID_EXPORT,
            "bytes": out_lib.stat().st_size,
            "sha256": sha256_file(out_lib),
            **codesign_details(out_lib),
        }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--os-root", type=Path, required=True)
    ap.add_argument("--unixnu", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()

    os_root = args.os_root.resolve()
    unixnu = args.unixnu.resolve()
    out = args.out.resolve()
    shutil.rmtree(out, ignore_errors=True)

    appsync_dir = out / "appsync"
    for sub in ("lib", "libexec", "helper", SPRINGBOARD_COPY):
        (appsync_dir / sub).mkdir(parents=True, exist_ok=True)
    wifi_xpc_dir = out / "wifi-xpc"
    wifi_xpc_dir.mkdir(parents=True, exist_ok=True)

    sdk = run("xcrun", "--sdk", "iphoneos", "--show-sdk-path", capture=True).stdout.strip()
    print(f"iPhoneOS SDK: {sdk}")

    # 1. Inspect and patch the 3 21H461 system executables first so we know exact Foundation versions
    patched_bytes = {}
    patch_meta = {}
    max_compat = (300, 0, 0)
    max_curr = (2500, 0, 0)
    for rel_src, rel_dst in TARGETS.items():
        orig_path = os_root / rel_src
        if not orig_path.is_file():
            raise SystemExit(f"Missing 21H461 system binary: {orig_path}")
        raw = orig_path.read_bytes()
        otool = run("otool", "-L", orig_path, capture=True).stdout
        print(f"=== {rel_src} ({len(raw)} B, sha256={hashlib.sha256(raw).hexdigest()}) ===\n{otool}")
        patched, meta = patch_macho_for_appsync(raw, DYLIB)
        patched_bytes[rel_src] = (rel_dst, patched, hashlib.sha256(raw).hexdigest())
        patch_meta[rel_src] = meta
        if meta["foundation_compat"] > max_compat:
            max_compat = meta["foundation_compat"]
        if meta["foundation_current"] > max_curr:
            max_curr = meta["foundation_current"]
        print(f"  -> patched mode={meta['mode']} subtype=0x{meta['subtype']:x} Foundation compat={fmt_macho_ver(meta['foundation_compat'])} curr={fmt_macho_ver(meta['foundation_current'])}")

    # Bump current_version slightly above max observed so dyld always accepts >= required compatibility
    dylib_compat = fmt_macho_ver(max_compat)
    dylib_curr = fmt_macho_ver((max(max_curr[0], max_compat[0]) + 10, max_curr[1], max_curr[2]))
    print(f"Building UniXNUAppSync.dylib with compatibility_version={dylib_compat}, current_version={dylib_curr}")

    common_flags = [
        "-target", TARGET,
        "-isysroot", sdk,
        "-fobjc-arc",
        "-O2", "-g0",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,-segalign,0x1000",
        "-framework", "Foundation",
    ]

    # 2. Build & sign UniXNUAppSync.dylib
    appsync_dylib = appsync_dir / "lib/UniXNUAppSync.dylib"
    run(
        "xcrun", "clang", *common_flags,
        "-dynamiclib",
        SRC_DIR / "AppSync.m", SRC_DIR / "Signing.m",
        "-install_name", DYLIB,
        "-Wl,-reexport_framework,Foundation",
        f"-Wl,-compatibility_version,{dylib_compat}",
        f"-Wl,-current_version,{dylib_curr}",
        "-o", appsync_dylib,
    )
    appsync_dylib.chmod(0o755)
    adhoc_sign(appsync_dylib, "org.unixnu.appsync")

    # 3. Build & sign libunixnu-ldid.dylib (static OpenSSL + libplist + Procursus ldid)
    ldid_info = build_ldid_library(
        sdk,
        appsync_dir / "lib" / LDID_LIB,
        appsync_dir / "libexec/appsync-licenses",
    )
    print(f"Built {LDID_LIB}: {ldid_info['bytes']} B, CDHash={ldid_info['cdhash']}")

    # 4. Build & sign unixnu-appinst + unixnu-appinstd
    with tempfile.TemporaryDirectory(prefix="tb371-ent-") as ent_tmp:
        ent_dir = Path(ent_tmp)

        appinst_bin = appsync_dir / "libexec/unixnu-appinst"
        run("xcrun", "clang", *common_flags, SRC_DIR / "appinst.m", "-lz", "-o", appinst_bin)
        appinst_bin.chmod(0o755)
        appinst_ent = ent_dir / "appinst.plist"
        appinst_ent.write_bytes(plistlib.dumps({
            "application-identifier": "org.unixnu.appinst",
            "platform-application": True,
            "com.apple.private.security.no-container": True,
            "com.apple.private.mobileinstall.allowedSPI": ["Install", "InstallForLaunchServices"],
            "com.apple.security.exception.mach-lookup.global-name": ["com.apple.mobile.installd"],
        }))
        adhoc_sign(appinst_bin, "org.unixnu.appinst", appinst_ent)

        appinstd_bin = appsync_dir / "libexec/unixnu-appinstd"
        run("xcrun", "clang", *common_flags, SRC_DIR / "appinstd.m", "-lz", "-o", appinstd_bin)
        appinstd_bin.chmod(0o755)
        appinstd_ent = ent_dir / "appinstd.plist"
        appinstd_ent.write_bytes(plistlib.dumps({
            "application-identifier": "org.unixnu.appinstd",
            "platform-application": True,
            "com.apple.private.security.no-container": True,
            "com.apple.private.mobileinstall.allowedSPI": [
                "Install", "InstallForLaunchServices", "Lookup", "Uninstall",
            ],
            "com.apple.security.exception.mach-lookup.global-name": [
                "com.apple.mobile.installd", "com.apple.lsd.mapdb", "com.apple.lsd.modifydb",
            ],
            "com.apple.lsapplicationworkspace.rebuildappdatabases": True,
        }))
        adhoc_sign(appinstd_bin, "org.unixnu.appinstd", appinstd_ent)

    # 5. Copy complete MobileInstallationHelperService.xpc and SpringBoard.app bundles, write patched binaries & re-sign
    for src_bundle, dst_rel in ((HELPER, "helper"), (SPRINGBOARD, SPRINGBOARD_COPY)):
        dst_bundle = appsync_dir / dst_rel
        shutil.copytree(os_root / src_bundle, dst_bundle, dirs_exist_ok=True, symlinks=True)
        run("chmod", "-R", "u+w", dst_bundle)
        (dst_bundle / "UniXNUAppSync.runtime").write_text("21H461\n")

    originals_report = {}
    signed_files = {}
    for rel_src, (rel_dst, patched, orig_sha) in patched_bytes.items():
        orig_path = os_root / rel_src
        dst_path = appsync_dir / rel_dst
        ent_before = read_entitlements(orig_path)
        id_before = codesign_details(orig_path)["identifier"]
        dst_path.write_bytes(patched)
        dst_path.chmod(0o755)
        adhoc_sign(dst_path)
        ent_after = read_entitlements(dst_path)
        info_after = codesign_details(dst_path)
        if ent_after != ent_before or info_after["identifier"] != id_before:
            raise ValueError(f"Entitlements or identifier changed for {rel_src}!")
        originals_report[rel_src] = {
            "sha256": orig_sha,
            "entitlements_count": len(ent_before),
            "entitlements_preserved": True,
            **patch_meta[rel_src],
        }
        signed_files["appsync/" + rel_dst] = {
            **info_after,
            "bytes": dst_path.stat().st_size,
            "sha256": sha256_file(dst_path),
        }

    for rel in ("lib/UniXNUAppSync.dylib", "lib/" + LDID_LIB, "libexec/unixnu-appinst", "libexec/unixnu-appinstd"):
        p = appsync_dir / rel
        signed_files["appsync/" + rel] = {
            **codesign_details(p),
            "bytes": p.stat().st_size,
            "sha256": sha256_file(p),
        }

    # 6. Merge BOTH org.unixnu.wifi.supplicant AND org.unixnu.appinstd into 21H461 launchd.plist + detached .sig
    spec = importlib.util.spec_from_file_location("boot_runtime", unixnu / "scripts/build-boot-runtime.py")
    boot_rt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(boot_rt)

    source_cache = os_root / "System/Library/xpc/launchd.plist"
    original_plist = plistlib.loads(source_cache.read_bytes())
    if original_plist.get("VersionNumber") != 7:
        raise ValueError(f"unexpected launchd cache VersionNumber: {original_plist.get('VersionNumber')}")

    with tempfile.TemporaryDirectory(prefix="tb371-daemons-") as dtmp:
        daemons_dir = Path(dtmp)
        wifi_job = {
            "Label": "org.unixnu.wifi.supplicant",
            "ProgramArguments": [
                "/private/var/ngpu/wifi-bin/unixnu-wpa_supplicant",
                "-Dsheng", "-ien0", "-c/private/var/ngpu/etc/wifi/wpa_supplicant.conf", "-q",
            ],
            "RunAtLoad": True,
            "KeepAlive": True,
            "ThrottleInterval": 3,
            "UserName": "root",
            "Umask": 0o77,
            "ProcessType": "Interactive",
            "StandardOutPath": "/var/log/unixnu-wifi.log",
            "StandardErrorPath": "/var/log/unixnu-wifi.log",
        }
        appinstd_job = {
            "Label": "org.unixnu.appinstd",
            "ProgramArguments": ["/private/var/ngpu/appsync/libexec/unixnu-appinstd"],
            "RunAtLoad": True,
            "KeepAlive": True,
            "ThrottleInterval": 3,
            "UserName": "root",
            "ProcessType": "Interactive",
            "StandardOutPath": "/var/log/unixnu-appinstd.log",
            "StandardErrorPath": "/var/log/unixnu-appinstd.log",
        }
        (daemons_dir / "org.unixnu.wifi.supplicant.plist").write_bytes(plistlib.dumps(wifi_job))
        (daemons_dir / "org.unixnu.appinstd.plist").write_bytes(plistlib.dumps(appinstd_job))

        merged_cache = wifi_xpc_dir / "launchd.plist"
        cache_report = boot_rt.merge_launchd_cache(source_cache, daemons_dir, merged_cache)
        cache_report.update(boot_rt.sign_launchd_cache(merged_cache))
        merged_loaded = plistlib.loads(merged_cache.read_bytes())
        assert merged_loaded["LaunchDaemons"].pop("/System/Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist") == wifi_job
        assert merged_loaded["LaunchDaemons"].pop("/System/Library/LaunchDaemons/org.unixnu.appinstd.plist") == appinstd_job
        assert merged_loaded == original_plist, "launchd cache merge altered an existing system entry!"

    # 7. Audit NGPUADD2 path length and file counts (drop symlinks if any; NGPUADD2 packs regular files only)
    total_files = 0
    total_bytes = 0
    max_path_len = 0
    longest_path = ""
    symlinks_removed = []
    for p in sorted(appsync_dir.rglob("*")):
        if p.is_symlink():
            symlinks_removed.append(p.relative_to(out).as_posix())
            p.unlink()
            continue
        if p.is_file():
            rel = p.relative_to(out).as_posix()
            total_files += 1
            total_bytes += p.stat().st_size
            if len(rel) > max_path_len:
                max_path_len = len(rel)
                longest_path = rel
    print(f"AppSync tree audit: files={total_files}, uncompressed={total_bytes} B, max_rel_len={max_path_len} ({longest_path}), symlinks_dropped={len(symlinks_removed)}")
    if max_path_len >= 219:
        raise ValueError(f"NGPUADD2 path exceeds 219 chars: {longest_path} ({max_path_len})")

    cdhashes = sorted({v["cdhash"] for v in signed_files.values()} | {cache_report["cdhash"]})
    trust = {
        "target": TARGET,
        "build": "21H461",
        "cdhashes": cdhashes,
        "launchd_cache_cdhash": cache_report["cdhash"],
    }
    report = {
        "built": True,
        "target": TARGET,
        "build": "21H461",
        "originals": originals_report,
        "files": signed_files,
        "launchd_cache": cache_report,
        "audit": {
            "total_files": total_files,
            "uncompressed_bytes": total_bytes,
            "max_path_len": max_path_len,
            "longest_path": longest_path,
            "symlinks_dropped": symlinks_removed,
        },
        "trust_cdhashes": cdhashes,
    }
    (out / "trust.json").write_text(json.dumps(trust, indent=2) + "\n")
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"SUCCESS: Built TB371FC 21H461 AppSync + appinstd runtime ({len(cdhashes)} CDHashes)")


if __name__ == "__main__":
    main()

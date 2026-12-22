#!/usr/bin/env python3
"""Offline type-0 (THIRD_PARTY_DONGLE) adaptation of audited iPadOS 17.7.11 (21H461)
non-PAC arm64 /usr/sbin/bluetoothd.

Code trampolines live in the unused, r-x mapped Mach-O header padding of __TEXT
(file 0x4000..0x5550 = VA 0x100004000..0x100005550). Capability publication lives in
/usr/lib/QcaBTType0.dylib (appended LC_LOAD_DYLIB at 0x2b40 so existing bind ordinals
stay unchanged), reached through two unused RW pointer slots at the zero-fill tail of
__DATA (0x100947ff0 / 0x100947ff8). Ad-hoc re-signing preserving identifier and
entitlements is performed afterwards by build-tb371-bluetooth-runtime.py.
"""

import hashlib
import struct
import sys

ORIGINAL_SHA256 = "3f1e4493ea6a76976625f7af58a8f330c0c90d82d9020b11110b4f3f5b758df4"
ORIGINAL_UUID = "0F836381-D07B-36E4-9DBB-8A44782B9C14"
BASE = 0x100000000
CAVE_START = 0x100004000
CAVE_END = 0x100005550
DYLIB = b"/usr/lib/QcaBTType0.dylib"

SLOT_PUBLISH = 0x100947FF0
SLOT_PREPARE_ADV = 0x100947FF8
BZERO_STUB = 0x100708BCC

NOP = 0xD503201F
RET = 0xD65F03C0
BLR_X16 = 0xD63F0200
STP_FP = 0xA9BF7BFD
MOV_FP = 0x910003FD
LDP_FP = 0xA8C17BFD
XZR = 31


def rel(pc, target, bits, shift=2):
    off = (target - pc) >> shift
    if not -(1 << (bits - 1)) <= off < (1 << (bits - 1)):
        raise ValueError(f"branch out of range {pc:#x}->{target:#x}")
    return off & ((1 << bits) - 1)


def b(pc, t):
    return 0x14000000 | rel(pc, t, 26)


def bl(pc, t):
    return 0x94000000 | rel(pc, t, 26)


def cbz_w(pc, rt, t):
    return 0x34000000 | (rel(pc, t, 19) << 5) | rt


def cbnz_w(pc, rt, t):
    return 0x35000000 | (rel(pc, t, 19) << 5) | rt


def cbz_x(pc, rt, t):
    return 0xB4000000 | (rel(pc, t, 19) << 5) | rt


def b_eq(pc, t):
    return 0x54000000 | (rel(pc, t, 19) << 5) | 0


def tbz(pc, rt, bit, t):
    return 0x36000000 | ((bit >> 5) << 31) | ((bit & 31) << 19) | (rel(pc, t, 14) << 5) | rt


def adrp(pc, rd, t):
    imm = ((t & ~0xFFF) - (pc & ~0xFFF)) >> 12
    if not -(1 << 20) <= imm < (1 << 20):
        raise ValueError(f"adrp out of range {pc:#x}->{t:#x}")
    imm &= (1 << 21) - 1
    return 0x90000000 | ((imm & 3) << 29) | ((imm >> 2) << 5) | rd


def add_imm(rd, rn, imm):
    assert 0 <= imm < 4096
    return 0x91000000 | (imm << 10) | (rn << 5) | rd


def ldr_x(rt, rn, off):
    assert off % 8 == 0 and 0 <= off < 0x8000
    return 0xF9400000 | ((off // 8) << 10) | (rn << 5) | rt


def str_x(rt, rn, off):
    assert off % 8 == 0 and 0 <= off < 0x8000
    return 0xF9000000 | ((off // 8) << 10) | (rn << 5) | rt


def ldrb_w(rt, rn, off):
    assert 0 <= off < 4096
    return 0x39400000 | (off << 10) | (rn << 5) | rt


def ldr_w(rt, rn, off):
    assert off % 4 == 0 and 0 <= off < 0x4000
    return 0xB9400000 | ((off // 4) << 10) | (rn << 5) | rt


def movz_w(rd, imm):
    assert 0 <= imm < 0x10000
    return 0x52800000 | (imm << 5) | rd


def movz_x(rd, imm):
    assert 0 <= imm < 0x10000
    return 0xD2800000 | (imm << 5) | rd


def cmp_w_imm(rn, imm):
    assert 0 <= imm < 4096
    return 0x7100001F | (imm << 10) | (rn << 5)


class Image:
    def __init__(self, data: bytes):
        self.d = bytearray(data)
        magic, cpu, sub, ft, ncmds, sizeofcmds, flags, _ = struct.unpack_from("<IiiIIIII", self.d, 0)
        if magic != 0xFEEDFACF or cpu != 0x0100000C or sub != 0:
            raise SystemExit(f"unexpected Mach-O header: magic={magic:#x} cpu={cpu:#x} sub={sub:#x}")
        self.ncmds = ncmds
        self.sizeofcmds = sizeofcmds
        self.load_cmds_end = 32 + sizeofcmds
        self.segments = []
        self.sections = []
        self.uuid = None
        off = 32
        for _ in range(ncmds):
            cmd, cmdsize = struct.unpack_from("<II", self.d, off)
            if cmd == 0x19:  # LC_SEGMENT_64
                name = self.d[off + 8 : off + 24].split(b"\0", 1)[0].decode("ascii", "replace")
                vmaddr, vmsize, fileoff, filesize, _, _, nsects, _ = struct.unpack_from("<QQQQIIII", self.d, off + 24)
                self.segments.append((name, vmaddr, vmsize, fileoff, filesize))
                soff = off + 72
                for _ in range(nsects):
                    sname = self.d[soff : soff + 16].split(b"\0", 1)[0].decode("ascii", "replace")
                    sseg = self.d[soff + 16 : soff + 32].split(b"\0", 1)[0].decode("ascii", "replace")
                    addr, size, foff = struct.unpack_from("<QQI", self.d, soff + 32)
                    self.sections.append((f"{sseg},{sname}", addr, size, foff))
                    soff += 80
            elif cmd == 0x1B:  # LC_UUID
                raw = self.d[off + 8 : off + 24]
                self.uuid = (
                    f"{raw[0:4].hex()}-{raw[4:6].hex()}-{raw[6:8].hex()}-"
                    f"{raw[8:10].hex()}-{raw[10:16].hex()}"
                ).upper()
            off += cmdsize
        if self.uuid != ORIGINAL_UUID:
            raise SystemExit(f"unexpected UUID {self.uuid}, expected {ORIGINAL_UUID}")

    def va_to_off(self, va):
        for _, vmaddr, _, fileoff, filesize in self.segments:
            if vmaddr <= va < vmaddr + filesize:
                return fileoff + (va - vmaddr)
        raise ValueError(f"VA {va:#x} not file-backed")

    def word(self, va):
        return struct.unpack_from("<I", self.d, self.va_to_off(va))[0]

    def expect(self, va, words):
        for i, w in enumerate(words):
            got = self.word(va + 4 * i)
            if got != w:
                raise SystemExit(f"patch site {va + 4 * i:#x}: got {got:#010x}, expected {w:#010x}")

    def put(self, va, words):
        for i, w in enumerate(words):
            struct.pack_into("<I", self.d, self.va_to_off(va + 4 * i), w & 0xFFFFFFFF)


def assemble(im: Image, va: int, program):
    words = [p(va + 4 * i) if callable(p) else p for i, p in enumerate(program)]
    im.put(va, words)
    return va + 4 * len(words)


def patch(data: bytes):
    actual_sha = hashlib.sha256(data).hexdigest()
    if actual_sha != ORIGINAL_SHA256:
        raise SystemExit(f"unexpected bluetoothd SHA-256: {actual_sha} != {ORIGINAL_SHA256}")
    im = Image(data)

    # Verify __TEXT header padding is completely zero before writing load command or cave
    first_text_off = min(foff for s, _, _, foff in im.sections if s.startswith("__TEXT,"))
    if im.load_cmds_end > 0x3F00 or first_text_off < (CAVE_END - BASE):
        raise SystemExit(f"header layout differs: cmds_end={im.load_cmds_end:#x} first_text={first_text_off:#x}")
    if any(im.d[im.load_cmds_end : first_text_off]):
        raise SystemExit("__TEXT header padding is not empty")

    # Verify __DATA tail slots are inside __DATA vmsize and outside every section
    data_seg = next(s for s in im.segments if s[0] == "__DATA")
    if not (data_seg[1] <= SLOT_PUBLISH and SLOT_PREPARE_ADV + 8 <= data_seg[1] + data_seg[2]):
        raise SystemExit("__DATA tail slots outside __DATA vmsize")
    for sname, saddr, ssize, _ in im.sections:
        if max(SLOT_PUBLISH, saddr) < min(SLOT_PREPARE_ADV + 8, saddr + ssize):
            raise SystemExit(f"__DATA tail slots overlap section {sname}")

    cave = CAVE_START

    # 1. Platform factory: force THIRD_PARTY_DONGLE (0) in the 3 BCM_4357 sites,
    #    at the shared BTControllerModel ctor thunk (0x1002d50e4), bypass
    #    unknown-product null-model abort (0x10031cc90), and return false from the
    #    kern.hv_vmm_present virtual machine check (0x10037792c) so chip init runs.
    for va in (0x10031B544, 0x10031C99C, 0x10031C9F0):
        im.expect(va, [movz_w(1, 0xF)])
        im.put(va, [movz_w(1, 0)])

    im.expect(0x1002D50E4, [b(0x1002D50E4, 0x1002D4680)])
    ctor_thunk = cave
    cave = assemble(im, cave, [
        movz_w(1, 0),
        lambda pc: b(pc, 0x1002D4680),
    ])
    im.put(0x1002D50E4, [b(0x1002D50E4, ctor_thunk)])

    im.expect(0x10031CC90, [cbz_w(0x10031CC90, 0, 0x10031CD10)])
    im.put(0x10031CC90, [NOP])

    im.expect(0x10037792C, [STP_FP, MOV_FP])
    im.put(0x10037792C, [movz_w(0, 0), RET])

    # 2. Chip registration 0x1001e1dc8: accept 0..0xf9f (was 1..0xf9f).
    im.expect(0x1001E1DC8, [0x51000409, 0x713E793F])
    im.put(0x1001E1DC8, [cmp_w_imm(0, 0xF9F), NOP])

    # 3. Vendor init 0x1001e1cdc (error site 0x1001e1d68, w19 == chip):
    #    chip 0 -> bzero ops table (0x100931940, 0x878 bytes), clear vendor event handler
    #    (0x1009321b8) and command-complete hooks (0x100931180, 0x100931188, 0x1009311a8),
    #    return 0 via epilogue.
    im.expect(0x1001E1D68, [movz_w(0, 2)])
    vendor_init_type0 = cave
    orig_vendor_err = cave + 13 * 4
    cave = assemble(im, cave, [
        lambda pc: cbnz_w(pc, 19, orig_vendor_err),
        lambda pc: adrp(pc, 0, 0x100931000),
        add_imm(0, 0, 0x940),
        movz_x(1, 0x878),
        lambda pc: bl(pc, BZERO_STUB),
        lambda pc: adrp(pc, 8, 0x100932000),
        str_x(XZR, 8, 0x1B8),
        lambda pc: adrp(pc, 8, 0x100931000),
        str_x(XZR, 8, 0x180),
        str_x(XZR, 8, 0x188),
        str_x(XZR, 8, 0x1A8),
        movz_w(0, 0),
        lambda pc: b(pc, 0x1001E1DA0),
        movz_w(0, 2),
        lambda pc: b(pc, 0x1001E1D6C),
    ])
    im.put(0x1001E1D68, [b(0x1001E1D68, vendor_init_type0)])

    # 4. Vendor callbacks 0x1001e1f9c (error 0x1001e2004, epilogue 0x1001e2040)
    #    and 0x1001e205c (error 0x1001e20a0, epilogue 0x1001e20dc):
    #    x19 == 0x100931000; chip == [x19, #0x830]; return cleanly for chip 0.
    cb_entries = []
    for err_site, epilogue in ((0x1001E2004, 0x1001E2040), (0x1001E20A0, 0x1001E20DC)):
        im.expect(err_site, [movz_w(0, 2)])
        entry = cave
        orig_err = cave + 3 * 4
        cave = assemble(im, cave, [
            ldr_w(8, 19, 0x830),
            lambda pc, t=orig_err: cbnz_w(pc, 8, t),
            lambda pc, ep=epilogue: b(pc, ep),
            movz_w(0, 2),
            lambda pc, s=err_site + 4: b(pc, s),
        ])
        im.put(err_site, [b(err_site, entry)])
        cb_entries.append(hex(entry))

    # 5. Init step 0x0C5B (Write Default Erroneous Data Reporting, 0x1001840a0):
    #    check support bit byte 18 mask 0x08 at SUPPORT_TABLE + 18 = 0x100945832;
    #    if unsupported, skip via CHAIN_NEXT(*(void**)0x100930de8) (0x10023e1f0).
    im.expect(0x1001840A0, [0xD100C3FF])  # sub sp, sp, #0x30
    step_0c5b = cave
    skip_0c5b = cave + 5 * 4
    cave = assemble(im, cave, [
        lambda pc: adrp(pc, 16, 0x100945000),
        ldrb_w(16, 16, 0x832),
        lambda pc: tbz(pc, 16, 3, skip_0c5b),
        0xD100C3FF,
        lambda pc: b(pc, 0x1001840A4),
        lambda pc: adrp(pc, 8, 0x100930000),
        ldr_x(0, 8, 0xDE8),
        lambda pc: b(pc, 0x10023E1F0),
    ])
    im.put(0x1001840A0, [b(0x1001840A0, step_0c5b)])

    # 6. Optional init callbacks tolerance: HostBufferSize (0x100184c08),
    #    SetControllerToHostFlowControl (0x100184c84), WriteErroneousDataReporting (0x100184cf4).
    #    Still log rejections, then advance with status 0 so standard init continues.
    im.expect(0x100184C60, [0xAA1303E0])  # mov x0, x19
    im.put(0x100184C60, [0xAA1F03E0])     # mov x0, xzr
    im.expect(0x100184C90, [0x710B341F, 0x540001C1])  # cmp w0, #0x2cd; b.ne 0x100184ccc
    im.put(0x100184C90, [cbz_w(0x100184C90, 0, 0x100184CCC), NOP])
    im.expect(0x100184D4C, [0xAA1303E0])  # mov x0, x19
    im.put(0x100184D4C, [0xAA1F03E0])     # mov x0, xzr

    # 7. Capability publication at the end of initCmdReadLeLocalSupportedFeaturesCB (0x1001846ec):
    #    call QcaBTType0.dylib's publish() via SLOT_PUBLISH (0x100947ff0), or fall back to ADVANCE.
    im.expect(0x1001846EC, [
        adrp(0x1001846EC, 1, 0x1007A7000),
        add_imm(1, 1, 0xDEB),
        movz_w(0, 0),
        bl(0x1001846F8, 0x100181A48),
    ])
    pub_entry = cave
    pub_fallback = cave + 8 * 4
    cave = assemble(im, cave, [
        STP_FP,
        MOV_FP,
        lambda pc: adrp(pc, 16, SLOT_PUBLISH),
        ldr_x(16, 16, SLOT_PUBLISH & 0xFFF),
        lambda pc: cbz_x(pc, 16, pub_fallback),
        BLR_X16,
        LDP_FP,
        RET,
        LDP_FP,
        lambda pc: adrp(pc, 1, 0x1007A7000),
        add_imm(1, 1, 0xDEB),
        movz_w(0, 0),
        lambda pc: b(pc, 0x100181A48),
    ])
    im.put(0x1001846EC, [
        bl(0x1001846EC, pub_entry),
        b(0x1001846F0, 0x1001846FC),
        NOP,
        NOP,
    ])

    # 8. Transport pre-stop (0x10015f238): stock code checks type == 0 (USB) then
    #    blindly jumps through [transport + 0x60], which is NULL for H4 (type == 1).
    im.expect(0x10015F238, [
        adrp(0x10015F238, 8, 0x100925000),
        ldr_x(8, 8, 0xD30),
        ldr_w(9, 8, 0),
        cbz_w(0x10015F244, 9, 0x10015F250),
        ldr_x(0, 8, 0x60),
    ])
    h4_prestop = cave
    h4_ret = cave + 7 * 4
    cave = assemble(im, cave, [
        lambda pc: adrp(pc, 8, 0x100925000),
        ldr_x(8, 8, 0xD30),
        ldr_w(9, 8, 0),
        cmp_w_imm(9, 1),
        lambda pc: b_eq(pc, h4_ret),
        lambda pc: cbz_w(pc, 9, h4_ret),
        lambda pc: b(pc, 0x10015F248),
        RET,
    ])
    im.put(0x10015F238, [b(0x10015F238, h4_prestop)])

    # 9. LeBroadcaster::stackDidStart (0x1005a405c): refresh mode (+0x88) via SLOT_PREPARE_ADV
    #    before native LE_GAP_InitAdvertising builds standard advertising sets.
    im.expect(0x1005A405C, [0xD10183FF])  # sub sp, sp, #0x60
    adv_start = cave
    adv_resume = cave + 5 * 4
    cave = assemble(im, cave, [
        0xA9BF7BE0,  # stp x0, x30, [sp, #-16]!
        lambda pc: adrp(pc, 16, SLOT_PREPARE_ADV),
        ldr_x(16, 16, SLOT_PREPARE_ADV & 0xFFF),
        lambda pc: cbz_x(pc, 16, adv_resume),
        BLR_X16,
        0xA8C17BE0,  # ldp x0, x30, [sp], #16
        0xD10183FF,  # sub sp, sp, #0x60
        lambda pc: b(pc, 0x1005A4060),
    ])
    im.put(0x1005A405C, [b(0x1005A405C, adv_start)])

    # 9b. LE random address refresh & advertising-set address fixes:
    #     - Queue 0x2005 (SetRandomAddress, id 0xa5) up front in _refreshLeAddressHelper
    #       (0x10020eb00) so an early scan enable does not fail with Invalid Parameters.
    #     - Always send 0x2035 (SetAdvertisingSetRandomAddress) on set start (0x1001f5c5c)
    #       even if a prior pre-create refresh cached the address after controller rejection.
    #     - Run the native finish/clear-busy-flag path (0x1002112e8 + 0x10018c08c) when
    #       non-connectable resolvable address generation falls back (0x10020edf0),
    #       preventing the 10s address-rotation watchdog restart (reason 4074).
    im.expect(0x10020EB00, [bl(0x10020EB00, 0x10020CEF8)])
    addr_first = cave
    addr_skip = cave + 8 * 4
    cave = assemble(im, cave, [
        lambda pc: bl(pc, 0x10020CEF8),
        ldrb_w(8, 19, 0),
        lambda pc: cbz_w(pc, 8, addr_skip),
        add_imm(8, 19, 1),
        str_x(8, 31, 0),
        0xAA1F03E1,  # mov x1, xzr
        movz_w(0, 0xA5),
        lambda pc: bl(pc, 0x100050934),
        lambda pc: b(pc, 0x10020EB04),
    ])
    im.put(0x10020EB00, [b(0x10020EB00, addr_first)])

    im.expect(0x1001F5C5C, [cbz_w(0x1001F5C5C, 8, 0x1001F5CB8)])
    im.put(0x1001F5C5C, [NOP])

    im.expect(0x10020EDF0, [b(0x10020EDF0, 0x10020EC20)])
    addr_fallback = cave
    cave = assemble(im, cave, [
        lambda pc: bl(pc, 0x1002112E8),
        lambda pc: bl(pc, 0x10018C08C),
        lambda pc: b(pc, 0x10020EC20),
    ])
    im.put(0x10020EDF0, [b(0x10020EDF0, addr_fallback)])

    # 10. Volatile root keys fallback in readRootKeys (0x10062dfd4):
    #     Still reads/writes real Keychain when available, but generates volatile keys
    #     instead of aborting/restarting bluetoothd if Keychain returns -34019 or write failure.
    root_key_reads = (0x10062E0AC, 0x10062E168, 0x10062E224, 0x10062E278, 0x10062E30C, 0x10062E604)
    for site in root_key_reads:
        w = im.word(site)
        if (w & 0xFF00001F) != 0x54000001:  # b.ne
            raise SystemExit(f"root key read branch mismatch at {site:#x}: {w:#010x}")
        imm19 = (w >> 5) & 0x7FFFF
        if imm19 & 0x40000:
            imm19 -= 0x80000
        im.put(site, [b(site, site + (imm19 << 2))])

    root_key_writes = (
        0x10062E114, 0x10062E1CC, 0x10062E34C, 0x10062E428,
        0x10062E46C, 0x10062E514, 0x10062E59C, 0x10062E674,
    )
    for site in root_key_writes:
        w = im.word(site)
        if (w & 0xFF00001F) != 0x34000000:  # cbz w0
            raise SystemExit(f"root key write branch mismatch at {site:#x}: {w:#010x}")
        imm19 = (w >> 5) & 0x7FFFF
        if imm19 & 0x40000:
            imm19 -= 0x80000
        im.put(site, [b(site, site + (imm19 << 2))])

    im.expect(0x10062E5CC, [0x350017C0])  # cbnz w0, 0x10062e8c4
    im.put(0x10062E5CC, [NOP])
    im.expect(0x10062E69C, [movz_w(24, 0x82)])
    im.put(0x10062E69C, [movz_w(24, 0)])
    im.expect(0x10062E738, [0xAA0003F8])  # mov x24, x0
    im.put(0x10062E738, [0xAA1F03F8])     # mov x24, xzr
    im.expect(0x10062E754, [0xAA0003F8])  # mov x24, x0
    im.put(0x10062E754, [0xAA1F03F8])     # mov x24, xzr

    if cave > CAVE_END:
        raise SystemExit(f"trampoline cave overflow: {cave:#x} > {CAVE_END:#x}")

    # 11. Append LC_LOAD_DYLIB /usr/lib/QcaBTType0.dylib after existing load commands.
    end = im.load_cmds_end
    size = (24 + len(DYLIB) + 1 + 7) & ~7
    if end + size > (CAVE_START - BASE):
        raise SystemExit("no load-command space before trampoline cave")
    cmd = struct.pack("<IIIIII", 0xC, size, 24, 2, 0x10000, 0x10000) + DYLIB
    im.d[end : end + size] = cmd + b"\0" * (size - len(cmd))
    struct.pack_into("<II", im.d, 16, im.ncmds + 1, im.sizeofcmds + size)

    out = bytes(im.d)
    info = {
        "input_sha256": ORIGINAL_SHA256,
        "output_sha256": hashlib.sha256(out).hexdigest(),
        "uuid": im.uuid,
        "cave_start": hex(CAVE_START),
        "cave_end": hex(cave),
        "ctor_thunk": hex(ctor_thunk),
        "vendor_init_type0": hex(vendor_init_type0),
        "vendor_callbacks": cb_entries,
        "step_0c5b": hex(step_0c5b),
        "publish_trampoline": hex(pub_entry),
        "h4_prestop": hex(h4_prestop),
        "advertising_start": hex(adv_start),
        "address_first": hex(addr_first),
        "address_fallback": hex(addr_fallback),
        "dylib": DYLIB.decode(),
    }
    return out, info


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: patch-tb371-bluetoothd-ios17.py <orig-bluetoothd> <out-bluetoothd>")
    with open(sys.argv[1], "rb") as f:
        src = f.read()
    patched, report = patch(src)
    with open(sys.argv[2], "wb") as f:
        f.write(patched)
    for k, v in report.items():
        print(f"{k}: {v}")

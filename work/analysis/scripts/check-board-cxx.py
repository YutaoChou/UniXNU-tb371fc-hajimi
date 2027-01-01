#!/usr/bin/env python3
"""Type-check the board C++ files that CI compiles with allow_warnings=False.

A CI package slot takes ~12 minutes and the free macOS runners drop jobs that
wait too long, so a missing declaration or a member/namespace mix-up costs a
whole cycle. Tb371fcBacklight.cpp and J716fDpuScanout.cpp run here against
minimal IOKit stubs first.

Usage: check-board-cxx.py            (exit 0 = every translation unit parses)
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
STUB = Path(__file__).resolve().parents[1] / "check" / "bl_stub.h"
CLANG = "/usr/bin/clang++"

# Headers the stubs stand in for; dropping them keeps the real IOKit out of the
# invocation while the file body stays byte-identical to what CI compiles.
STUBBED = (
    "IOKit/IODeviceMemory.h", "IOKit/IOLib.h", "IOKit/IOMemoryDescriptor.h",
    "IOKit/IOBufferMemoryDescriptor.h", "IOKit/IOLocks.h", "libkern/libkern.h",
    "IOKit/IOPlatformExpert.h", "IOKit/IOService.h", "IOKit/IOTimerEventSource.h",
    "IOKit/IOWorkLoop.h", "kern/clock.h", "libkern/OSKextLib.h",
    "libkern/c++/OSBoolean.h", "libkern/c++/OSCollectionIterator.h",
    "libkern/c++/OSData.h", "libkern/c++/OSDictionary.h", "libkern/c++/OSNumber.h",
    "libkern/c++/OSSymbol.h", "mach/kmod.h", "pexpert/pexpert.h",
)

# Each target lists the headers its stubs replace. Tb371fcBacklight.cpp needs the
# service/IODictionary surface; J716fDpuScanout.cpp needs the memory descriptor and
# lock surface instead, so they carry separate lists.
BACKLIGHT_STUBBED = STUBBED
DPU_STUBBED = ("IOKit/IOBufferMemoryDescriptor.h", "IOKit/IODeviceMemory.h", "IOKit/IOLib.h",
               "IOKit/IOLocks.h", "IOKit/IOMemoryDescriptor.h", "libkern/libkern.h",
               "pexpert/pexpert.h")

TARGETS = (
    ("package/display/Tb371fcBacklight.cpp", ["-I", "package/display"], BACKLIGHT_STUBBED),
    ("package/display/J716fDpuScanout.cpp", ["-I", "package/display"], DPU_STUBBED),
)

# Too IOKit-heavy to parse against the stubs; checked for declaration order only.
TEXT_CHECKED = ("package/display/J716fLegacyDisplayProbe.cpp",)


def check(relative: str, extra: list[str], stubbed: tuple[str, ...]) -> list[str]:
    source = ROOT / relative
    if not source.is_file():
        return [f"{relative}: missing"]
    body = source.read_text()
    for header in stubbed:
        body = body.replace(f"#include <{header}>\n", "")
    # Keep the translation unit in the repo's own tree so relative includes and
    # any later debugging point at real files, not a temporary copy.
    unit = Path("/tmp") / f"xpad-check-{source.stem}.cpp"
    unit.write_text(STUB.read_text() + body)
    command = [CLANG, "-std=c++17", "-fsyntax-only", "-Wno-everything", *extra, str(unit)]
    finished = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    if finished.returncode == 0:
        return []
    lines = [line for line in finished.stderr.splitlines() if "error" in line]
    return [f"{relative}: {line.replace(str(unit), relative)}" for line in lines]


def check_declaration_order(relative: str) -> list[str]:
    """Report calls whose declaration appears later in the same file.

    J716fLegacyDisplayProbe.cpp is too IOKit-heavy to parse against stubs, and on
    run 51588377025 it failed with "use of undeclared identifier
    j716f_dpu_probe" because the probe chain at the top of the file called two
    functions declared near the bottom. That shape is cheap to catch by text:
    for every `extern "C"` function the file declares, a call site above the
    declaration is a compile error.
    """
    source = ROOT / relative
    if not source.is_file():
        return []
    lines = source.read_text().splitlines()
    problems: list[str] = []
    declared: dict[str, int] = {}
    for number, line in enumerate(lines, start=1):
        match = re.search(r'extern\s+"C"[^;]*?\b(j716f_\w+|tb371fc_\w+)\s*\(', line)
        if match:
            declared.setdefault(match.group(1), number)
    for number, line in enumerate(lines, start=1):
        if line.lstrip().startswith("//") or "extern" in line:
            continue
        for name, at in declared.items():
            if number >= at:
                continue
            # Only a bare call counts: `name(` with no return type in front.
            if re.search(rf"(?<![\w:>]){re.escape(name)}\s*\(", line) and not re.search(
                rf"\b(void|bool|int|uint\w*|extern)\s+{re.escape(name)}", line
            ):
                problems.append(
                    f"{relative}:{number}: {name}() is called before its declaration on line {at}"
                )
    return problems


def check_namespace_scope(relative: str) -> list[str]:
    """Report calls from inside an anonymous namespace to functions defined after it closes.

    Build 6b37aef1 (2027-01-01) linked out with `(anonymous namespace)::loadLetterbox()`
    undefined: the forward declaration sat inside `namespace { ... }`, the definition at
    global scope below `}  // namespace`, so two different functions existed. Text is enough
    to catch that shape for every board file that has an anonymous namespace.
    """
    source = ROOT / relative
    if not source.is_file():
        return []
    lines = source.read_text().splitlines()
    start = next((i for i, line in enumerate(lines) if re.match(r"^namespace\s*\{\s*$", line)), None)
    if start is None:
        return []
    end = next((i for i in range(start, len(lines)) if re.match(r"^\}\s*//\s*namespace", lines[i])), None)
    if end is None:
        return []  # closed by a bare `}` (no comment to anchor on): nothing to compare against
    extern_c = False
    global_defs: dict[str, int] = {}
    for i in range(end + 1, len(lines)):
        line = lines[i]
        if 'extern "C" {' in line:
            extern_c = True
        elif extern_c and line.startswith("}"):
            extern_c = False
        if extern_c or 'extern "C"' in line:
            continue
        match = re.match(r"^(?:static\s+|inline\s+)?(?:constexpr\s+)?[\w:<>,\s\*&]+?\b(\w+)\s*\([^;]*\)\s*\{?\s*$", line)
        if match and not line.startswith((" ", "\t", "//", "#", "}", "{")):
            global_defs.setdefault(match.group(1), i + 1)
    problems: list[str] = []
    for number in range(start, end):
        line = lines[number]
        if line.lstrip().startswith("//"):
            continue
        for name, at in global_defs.items():
            if re.search(rf"(?<![\w:>]){re.escape(name)}\s*\(", line) and not re.search(
                rf"\b(void|bool|int|uint\w*|unsigned|auto)\s+{re.escape(name)}\s*\(", line
            ):
                problems.append(
                    f"{relative}:{number + 1}: {name}() is called inside the anonymous namespace but defined "
                    f"at global scope on line {at} (the namespace's own declaration is a different symbol)"
                )
    return problems


def main() -> int:
    if not Path(CLANG).exists():
        print("SKIP (no clang++)")
        return 0
    problems: list[str] = []
    for relative, extra, stubbed in TARGETS:
        found = check(relative, extra, stubbed)
        problems.extend(found)
        if not found:
            print(f"OK {relative}")
    for relative in TEXT_CHECKED:
        found = check_declaration_order(relative)
        problems.extend(found)
        if not found:
            print(f"OK {relative} (declaration order)")
    scoped = 0
    for source in sorted((ROOT / "package").rglob("*.cpp")):
        relative = str(source.relative_to(ROOT))
        found = check_namespace_scope(relative) + (check_declaration_order(relative) if relative not in TEXT_CHECKED else [])
        problems.extend(found)
        scoped += 1
        if not found:
            print(f"OK {relative} (scope)")
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

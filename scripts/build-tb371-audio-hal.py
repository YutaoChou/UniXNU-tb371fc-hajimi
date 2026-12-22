#!/usr/bin/env python3
"""Build the TB371FC audio server plug-in (hal/ShengAudioPlugIn.c) as an iOS driver bundle, signed ad hoc.

  build-tb371-audio-hal.py OUTDIR

Writes OUTDIR/ShengAudio.driver and OUTDIR/trust.json (the executable's CDHash, for the owner trust cache).
The iOS SDK has no audio server plug-in headers; the macOS SDK's CoreAudio headers declare the same
interface and are used for the build only."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
AUDIO_INC = ROOT / 'package/audio'
if not (AUDIO_INC / 'ShengAudioAbi.h').is_file():
    AUDIO_INC = ROOT / 'kits/j716f/audio'

if len(sys.argv) != 2:
    sys.exit(__doc__)

out = Path(sys.argv[1]).resolve()
ios = subprocess.check_output(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
mac = subprocess.check_output(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True).strip()
bundle = out / 'ShengAudio.driver'
shutil.rmtree(bundle, ignore_errors=True)
bundle.mkdir(parents=True)

with tempfile.TemporaryDirectory() as tmp:
    headers = Path(tmp) / 'CoreAudio'
    headers.mkdir()
    for name in ('AudioServerPlugIn.h', 'AudioHardwareBase.h', 'AudioHardware.h'):
        (headers / name).symlink_to(Path(mac) / 'System/Library/Frameworks/CoreAudio.framework/Headers' / name)
    executable = bundle / 'ShengAudio'
    subprocess.run(
        [
            'xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-isysroot', ios,
            '-I', tmp, '-I', str(AUDIO_INC), '-O2', '-g0',
            '-Wall', '-Wextra', '-Werror', '-bundle', '-fvisibility=hidden',
            '-framework', 'CoreFoundation', '-framework', 'IOKit',
            str(ROOT / 'hal/ShengAudioPlugIn.c'), '-o', str(executable),
        ],
        check=True,
    )

shutil.copy(ROOT / 'hal/Info.plist', bundle / 'Info.plist')
subprocess.run(
    ['codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', 'org.unixnu.sheng.audio', str(bundle)],
    check=True,
)
subprocess.run(['codesign', '--verify', '--strict', str(bundle)], check=True)
detail = subprocess.run(['codesign', '--display', '--verbose=4', str(bundle)], capture_output=True, text=True, check=True).stderr
match = re.search(r'^CDHash=([0-9a-f]{40})$', detail, re.M)
if not match:
    raise SystemExit(f'Failed to extract CDHash from codesign output:\n{detail}')
cdhash = match.group(1)
(out / 'trust.json').write_text(json.dumps({'cdhash': cdhash}, indent=2) + '\n', encoding='utf-8')
print(f'{bundle} CDHash {cdhash}')

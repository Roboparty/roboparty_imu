#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 dgldgl
"""Host-side file edits used by the MCT7123 initialization flow (split out of
init_imu.sh; behaviour unchanged).

Usage:
  mct7123_patch.py yaml   <robot.yaml> <apply 0|1> <can_interface>
  mct7123_patch.py driver <mct7123_imu_driver.cpp> <apply 0|1>

stdout and exit codes keep the pre-split contract that init_imu.sh parses:
RESULT ok / RESULT changed=N / RESULT would_change=N / CHANGED / WOULD /
BACKUP / MISSING; exit code is 4 when the imu section of robot.yaml lacks a
required key.
"""

import re
import shutil
import sys
import time


def patch_yaml(path, apply_flag, iface):
    target = {
        'imu_id': '1',
        'imu_interface_type': '"canfd"',
        'imu_interface': '"%s"' % iface,
        'imu_type': '"MCT7123"',
    }

    with open(path, 'rb') as f:
        raw = f.read()
    crlf = b'\r\n' in raw
    text = raw.decode('utf-8', errors='surrogateescape')
    nl = '\r\n' if crlf else '\n'
    lines = text.replace('\r\n', '\n').split('\n')

    in_imu = False
    seen = {}
    changed = []
    for i, line in enumerate(lines):
        m = re.match(r'^(\S.*?):\s*$', line)
        if m and not line.startswith((' ', '\t')):
            in_imu = (m.group(1).strip() == 'imu')
            continue
        if not in_imu:
            continue
        m = re.match(r'^(\s+)([A-Za-z_][A-Za-z0-9_]*):(\s*)(.*?)(\s*)$', line)
        if not m:
            continue
        indent, key, _sp, val, _tail = m.groups()
        seen[key] = val
        if key in target and val != target[key]:
            if apply_flag:
                lines[i] = '%s%s: %s' % (indent, key, target[key])
                changed.append((key, val, target[key]))
            else:
                changed.append((key, val, target[key]))

    for key, want in target.items():
        if key not in seen:
            print('MISSING %s' % key)
            sys.exit(4)

    if changed and apply_flag:
        bak = '%s.bak.mctimu.%s' % (path, time.strftime('%Y%m%d-%H%M%S'))
        shutil.copy2(path, bak)
        with open(path, 'wb') as f:
            f.write(nl.join(lines).encode('utf-8', errors='surrogateescape'))
        print('BACKUP %s' % bak)
        for k, a, b in changed:
            print('CHANGED %s: %s -> %s' % (k, a, b))
        print('RESULT changed=%d' % len(changed))
    elif changed:
        for k, a, b in changed:
            print('WOULD %s: %s -> %s' % (k, a, b))
        print('RESULT would_change=%d' % len(changed))
    else:
        print('RESULT ok')


def patch_driver(path, apply_flag):
    with open(path, 'rb') as f:
        raw = f.read()
    crlf = b'\r\n' in raw
    text = raw.decode('utf-8', errors='surrogateescape')
    nl = '\r\n' if crlf else '\n'
    lines = text.replace('\r\n', '\n').split('\n')

    pat = re.compile(r'^(\s*sensor_data_\.)(quat_y|quat_z|pitch|yaw)(\s*=\s*)frd_to_flu_yz\(\2\);')
    hits = []
    for i, line in enumerate(lines):
        if pat.match(line):
            hits.append(i)

    if not hits:
        print('RESULT ok')
        sys.exit(0)

    if not apply_flag:
        for i in hits:
            print('WOULD %s' % lines[i].strip())
        print('RESULT would_change=%d' % len(hits))
        sys.exit(0)

    bak = '%s.bak.mctimu.%s' % (path, time.strftime('%Y%m%d-%H%M%S'))
    shutil.copy2(path, bak)
    for i in hits:
        lines[i] = pat.sub(r'\1\2\3\2;', lines[i])
    # Also update the hard-coded FRD->FLU comments to match the current setup, so the next reader is not misled.
    for i, line in enumerate(lines):
        if 'MCT7123 reports data in FRD' in line:
            lines[i] = re.sub(r'//.*FRD.*', '// IMU is configured with behavior=0 (NWU/FLU), so no axis conversion is needed.', line)
        elif 'which is a 180-degree basis rotation about x' in line:
            lines[i] = re.sub(r'//.*', '// (If behavior is reset to 1 / NED-FRD, y and z must be negated here.)', line)
    with open(path, 'wb') as f:
        f.write(nl.join(lines).encode('utf-8', errors='surrogateescape'))
    print('BACKUP %s' % bak)
    for i in hits:
        print('CHANGED %s' % lines[i].strip())
    print('RESULT changed=%d' % len(hits))


def main(argv):
    if len(argv) > 1 and argv[1] == 'yaml':
        if len(argv) != 5:
            return 2
        return patch_yaml(argv[2], argv[3] == '1', argv[4])
    if len(argv) > 1 and argv[1] == 'driver':
        if len(argv) != 4:
            return 2
        return patch_driver(argv[2], argv[3] == '1')
    sys.stderr.write(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv))

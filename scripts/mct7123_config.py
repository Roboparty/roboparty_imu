#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 dgldgl

import socket
import struct
import sys
import time

CAN_RAW_FD_FRAMES = 5
CFG_CAN_ID = 0x183
PAYLOAD_LEN = 64
BRS = 0x01
OK_VER = 0xCF01

DEFAULTS = {
    'sentence': 0, 'rate': 0, 'orient': 0, 'fusion': 0,
    'lat': 0.0, 'lon': 0.0, 'height': 0.0,
    'outif': 0, 'mask': 0x01, 'canid': 0x180, 'alias': '',
    'uart_baud': 2, 'can_baud': 0, 'spi_mode': 0, 'behavior': 0,
}

GOLDEN_SEL0 = ('0002050000000000000000000000000000000000000000000001800100000000'
               '0000000002000000000000000000000000000000000000000000000001cfb03e')


def crc16_ccitt(data, length):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for i in range(length):
        crc ^= data[i] << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


assert crc16_ccitt(bytes(62), 62) == 0xC9DB, 'CRC self-test failed'


def pack_payload(cfg, selector=0):
    p = bytearray(PAYLOAD_LEN)
    p[0] = cfg['sentence'] & 0xFF
    p[1] = cfg['rate'] & 0xFF
    p[2] = cfg['orient'] & 0xFF
    p[3] = cfg['fusion'] & 0xFF
    struct.pack_into('<d', p, 4, float(cfg['lat']))
    struct.pack_into('<d', p, 12, float(cfg['lon']))
    struct.pack_into('<f', p, 20, float(cfg['height']))
    p[24] = cfg['outif'] & 0xFF
    p[25] = cfg['mask'] & 0xFF
    struct.pack_into('<H', p, 26, cfg['canid'] & 0xFFFF)
    p[28:36] = str(cfg['alias']).encode('ascii', errors='replace')[:8].ljust(8, b'\x00')
    p[36] = cfg['uart_baud'] & 0xFF
    p[37] = cfg['can_baud'] & 0xFF
    p[38] = cfg['spi_mode'] & 0xFF
    struct.pack_into('<H', p, 39, cfg['behavior'] & 0xFFFF)
    p[59] = selector & 0xFF
    # This firmware accepts the complete configuration with selector=0 only;
    # partial-selector writes (1-15) are ignored. Selector 0 carries version 0xCF01.
    struct.pack_into('<H', p, 60, 0xCF01 if selector == 0 else 0x0000)
    struct.pack_into('<H', p, 62, crc16_ccitt(p, 62))
    return bytes(p)


def open_bus(iface):
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        s.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    except OSError as exc:
        raise SystemExit('CAN interface %s does not support FD frames: %s' % (iface, exc))
    s.bind((iface,))
    s.settimeout(0.2)
    return s


def send_fd(s, can_id, data):
    data = bytes(data).ljust(PAYLOAD_LEN, b'\x00')[:PAYLOAD_LEN]
    frame = struct.pack('=IBBBB', can_id, len(data), BRS, 0, 0) + data
    s.send(frame)


def recv_loop(s, seconds, want_id):
    out = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            raw = s.recv(128)
        except socket.timeout:
            continue
        except OSError:
            continue
        if len(raw) < 72:
            continue
        can_id, length, flags, _, _ = struct.unpack('=IBBBB', raw[:8])
        if can_id != want_id:
            continue
        out.append((can_id, raw[8:8 + min(length, PAYLOAD_LEN)], flags))
    return out


def parse_cfg(payload):
    if len(payload) < 64:
        return None
    ver = struct.unpack_from('<H', payload, 60)[0]
    crc_ok = crc16_ccitt(payload, 62) == struct.unpack_from('<H', payload, 62)[0]
    return {
        'ver': ver, 'crc_ok': crc_ok,
        'sentence': payload[0], 'rate': payload[1], 'orient': payload[2],
        'fusion': payload[3], 'mask': payload[25],
        'behavior': struct.unpack_from('<H', payload, 39)[0],
        'canid': struct.unpack_from('<H', payload, 26)[0],
        'raw': payload,
    }


def read_cfg(iface, tries=3):
    s = open_bus(iface)
    best = None
    for _ in range(tries):
        send_fd(s, CFG_CAN_ID, bytes(PAYLOAD_LEN)) 
        got = recv_loop(s, 1.6, CFG_CAN_ID)
        for _, payload, _ in got:
            c = parse_cfg(payload)
            if c and c['ver'] == OK_VER and c['crc_ok']:
                s.close()
                return c
            best = c
    s.close()
    return best if best and best['ver'] == OK_VER else None


def write_cfg(iface, selector, **kv):
    cfg = dict(DEFAULTS)
    cfg.update(kv)
    payload = pack_payload(cfg, selector)
    s = open_bus(iface)
    for _ in range(3):
        send_fd(s, CFG_CAN_ID, payload)
        time.sleep(0.5)
    s.close()
    return payload


def cmd_selftest():
    cfg = dict(DEFAULTS)
    cfg.update(rate=2, orient=5, mask=1, behavior=0)
    payload = pack_payload(cfg, 0)
    assert payload.hex() == GOLDEN_SEL0, 'selector0 payload differs from the expected frame'
    assert payload[2] == 5, 'orientation index must be 5'
    assert payload[25] == 1, 'only imu0 must be enabled'
    assert payload[59] == 0, 'selector must be 0 for a full configuration write'
    assert crc16_ccitt(payload, 62) == struct.unpack_from('<H', payload, 62)[0], 'CRC mismatch'
    print('SELFTEST_OK')


def cmd_read(iface):
    c = read_cfg(iface)
    if not c:
        print('READ_FAIL no valid config frame within 3 attempts')
        return 3
    print('READ_OK behavior=%d rate=%d orient=%d mask=%d sentence=%d fusion=%d canid=0x%X raw=%s'
          % (c['behavior'], c['rate'], c['orient'], c['mask'], c['sentence'],
             c['fusion'], c['canid'], c['raw'][:4].hex()))
    return 0


def cmd_write(iface, selector, pairs):
    kv = {}
    for item in pairs:
        k, v = item.split('=', 1)
        kv[k] = int(v, 0)
    payload = write_cfg(iface, selector, **kv)
    print('WRITE_SENT selector=%d %s payload=%s' % (selector, ' '.join(pairs), payload.hex()))
    return 0


def cmd_count(iface, seconds):
    s = open_bus(iface)
    n = {0x181: 0, 0x182: 0}
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            raw = s.recv(128)
        except socket.timeout:
            continue
        except OSError:
            continue
        if len(raw) < 8:
            continue
        can_id = struct.unpack('=I', raw[:4])[0]
        if can_id in n:
            n[can_id] += 1
    s.close()
    secs = max(seconds, 0.001)
    print('COUNT 0x181=%d 0x182=%d over %.1fs => %.0fHz / %.0fHz'
          % (n[0x181], n[0x182], secs, n[0x181] / secs, n[0x182] / secs))
    return 0


def main(argv):
    if len(argv) < 2:
        return 2
    cmd = argv[1]
    if cmd == 'selftest':
        cmd_selftest()
        return 0
    if cmd == 'read':
        return cmd_read(argv[2])
    if cmd == 'write':
        return cmd_write(argv[2], int(argv[3]), argv[4:])
    if cmd == 'count':
        return cmd_count(argv[2], float(argv[3]))
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv))

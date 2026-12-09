#!/bin/bash

# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 Luo1imasi
# Copyright (C) 2026 wentywenty
# IMU 配置统一入口：HiPNUC (J1939) / MCT7123 (CAN FD)
#
# HiPNUC 保持原有调用方式，默认直接执行。
# MCT7123 默认直接执行；仅在使用 --check 时改为只检查。

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

usage() {
    cat <<'EOF'
统一 IMU 初始化脚本

用法:
  ./init_imu.sh hipnuc [can_interface] 配置 HiPNUC（默认 can_imu）
  ./init_imu.sh mct7123 [options]      初始化 MCT7123（CAN FD）
  ./init_imu.sh --help                 显示本帮助

MCT7123 常用选项:
  --iface can4         CAN FD 接口，默认 can4
  --deploy PATH        部署目录，默认自动识别
  --service-yaml PATH  rp-server 使用的 robot.yaml，默认 /opt/roboparty/share/roboparty_inference/robots/rpo/robot.yaml
  --ros-setup PATH      ROS setup.bash，默认自动识别 jazzy/humble
  --robot rpo          机器人型号，默认 rpo
  --restart-service    完成后重启 rp-server.service
  --check              仅检查，不修改任何内容
  --no-build           只改配置，不运行 colcon
  --skip-reg           跳过 IMU 寄存器读写
  --force              寄存器一致也重新写入
  --help               显示本帮助

示例:
  ./init_imu.sh hipnuc can0
  ./init_imu.sh mct7123 --iface can4
  ./init_imu.sh mct7123 --iface can4 --check
  ./init_imu.sh mct7123 --iface can_imu --deploy /home/robo/roboparty_deploy
  ./init_imu.sh mct7123 --iface can_imu --no-build
EOF
    exit "${1:-0}"
}

run_mct7123() {
set -uo pipefail

NAME=setup_mctimu
VERSION=1.0

IFACE=can4
IFACE_AUTO=1
DEPLOY=
ROBOT=rpo
SERVICE_YAML=
SERVICE_YAML_EXPLICIT=0
ROS_SETUP=
RESTART_SERVICE=0
APPLY=1
DO_BUILD=1
ASSUME_YES=0
FORCE=0
SKIP_REG=0

# 目标值 —— 来自 2026-12-02/03 那次调试的最终状态
TGT_BEHAVIOR=0      # 0=NWU/FLU
TGT_RATE=2          # 2=500Hz
TGT_ORIENT=5        # 安装方向索引
TGT_BITRATE=500000
TGT_DBITRATE=2000000

C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_B=$'\033[36m'; C_0=$'\033[0m'
if [ ! -t 1 ]; then C_R=; C_G=; C_Y=; C_B=; C_0=; fi

say()  { printf '%s\n' "$*"; }
hdr()  { printf '\n%s%s%s\n' "$C_B" "── $* ──" "$C_0"; }
ok()   { printf '%s  ✓%s %s\n' "$C_G" "$C_0" "$*"; }
warn() { printf '%s  !%s %s\n' "$C_Y" "$C_0" "$*"; }
bad()  { printf '%s  ✗%s %s\n' "$C_R" "$C_0" "$*"; }
die()  { bad "$*"; exit 1; }

PROBLEMS=0
CHANGED=0
note_problem() { PROBLEMS=$((PROBLEMS + 1)); }

while [ $# -gt 0 ]; do
  case "$1" in
    --check)      APPLY=0 ;;
    --yes|-y)     ASSUME_YES=1 ;;
    --no-build)   DO_BUILD=0 ;;
    --skip-reg)   SKIP_REG=1 ;;
    --force)      FORCE=1 ;;
    --iface)      IFACE=${2:?}; IFACE_AUTO=0; shift ;;
    --iface=*)    IFACE=${1#*=}; IFACE_AUTO=0 ;;
    --deploy)     DEPLOY=${2:?}; shift ;;
    --deploy=*)   DEPLOY=${1#*=} ;;
    --service-yaml) SERVICE_YAML=${2:?}; SERVICE_YAML_EXPLICIT=1; shift ;;
    --service-yaml=*) SERVICE_YAML=${1#*=}; SERVICE_YAML_EXPLICIT=1 ;;
    --ros-setup)  ROS_SETUP=${2:?}; shift ;;
    --ros-setup=*) ROS_SETUP=${1#*=} ;;
    --robot)      ROBOT=${2:?}; shift ;;
    --robot=*)    ROBOT=${1#*=} ;;
    --restart-service) RESTART_SERVICE=1 ;;
    -h|--help)    usage ;;
    *)            die "未知参数: $1（--help 看用法）" ;;
  esac
  shift
done

if [ "$IFACE_AUTO" -eq 1 ]; then
  if ! ip -br link show "$IFACE" >/dev/null 2>&1; then
    if ip -br link show can_imu >/dev/null 2>&1; then
      IFACE=can_imu
    fi
  fi
fi

if [ -z "$DEPLOY" ]; then
  candidate=$(cd "$SCRIPT_DIR/../.." 2>/dev/null && pwd || true)
  if [ -n "$candidate" ] && [ -f "$candidate/src/inference/robots/$ROBOT/robot.yaml" ]; then
    DEPLOY="$candidate"
  elif [ -d /home/robo/roboparty_deploy ]; then
    DEPLOY=/home/robo/roboparty_deploy
  elif [ -d /home/sunrise/roboparty_deploy ]; then
    DEPLOY=/home/sunrise/roboparty_deploy
  else
    DEPLOY=/home/robo/roboparty_deploy
  fi
fi

if [ -z "$SERVICE_YAML" ]; then
  SERVICE_YAML="/opt/roboparty/share/roboparty_inference/robots/$ROBOT/robot.yaml"
fi

TMPD=$(mktemp -d 2>/dev/null || mktemp -d -t mctimu)
trap 'rm -rf "$TMPD"' EXIT
IMPL="$TMPD/mctimu_impl.py"

# -----------------------------------------------------------------------------
# 内嵌 Python 实现（SocketCAN FD 读写 MD7123 配置；纯标准库，无 can-utils 依赖）
# 配置帧格式: 64 字节，CF01 协议，0x183 通道；发送全 0 帧(CRC 故意错)即触发回读。
# -----------------------------------------------------------------------------
cat > "$IMPL" <<'PYEOF'
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MD7123 / MCT7123 配置读写 + 帧率统计（SocketCAN FD，纯标准库）。

协议与 D:/md7123_cfg_linux/md7123_cfg_linux.py 一致（CF01，64B 载荷，0x183）。
本文件由 init_imu.sh 的 mct7123 模式运行时生成，不要单独改。
"""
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
    'outif': 0, 'mask': 0x0F, 'canid': 0x180, 'alias': '',
    'uart_baud': 2, 'can_baud': 0, 'spi_mode': 0, 'behavior': 1,
}

# 黄金自检：这两个载荷在 2026-12-03 的调试中真实发过并被设备回读确认
GOLDEN_SEL15 = ('000000000000000000000000000000000000000000000000000f800100000000'
                '0000000002000000000000000000000000000000000000000000000f00000507')
GOLDEN_SEL2 = ('000205000000000000000000000000000000000000000000000f800100000000'
               '0000000002000000000000000000000000000000000000000000000200000580')


def crc16_ccitt(data, length):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)。"""
    crc = 0xFFFF
    for i in range(length):
        crc ^= data[i] << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


assert crc16_ccitt(bytes(62), 62) == 0xC9DB, 'CRC 实现自检失败'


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
    # CF01 黄金规则：批量写(selector=0) 版本号 0xCF01；单项写(1~15) 填 0x0000
    struct.pack_into('<H', p, 60, 0xCF01 if selector == 0 else 0x0000)
    struct.pack_into('<H', p, 62, crc16_ccitt(p, 62))
    return bytes(p)


def open_bus(iface):
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        s.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    except OSError as exc:
        raise SystemExit('CAN 口 %s 不支持 FD 帧：%s' % (iface, exc))
    s.bind((iface,))
    s.settimeout(0.2)
    return s


def send_fd(s, can_id, data):
    data = bytes(data).ljust(PAYLOAD_LEN, b'\x00')[:PAYLOAD_LEN]
    frame = struct.pack('=IBBBB', can_id, len(data), BRS, 0, 0) + data
    s.send(frame)


def recv_loop(s, seconds, want_id):
    """收集 seconds 秒内 want_id 的 FD 帧，返回 (can_id, payload) 列表。"""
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
        'fusion': payload[3], 'behavior': struct.unpack_from('<H', payload, 39)[0],
        'canid': struct.unpack_from('<H', payload, 26)[0],
        'raw': payload,
    }


def read_cfg(iface, tries=3):
    s = open_bus(iface)
    best = None
    for _ in range(tries):
        send_fd(s, CFG_CAN_ID, bytes(PAYLOAD_LEN))   # 全 0 + 错 CRC = 读请求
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
    assert pack_payload({'behavior': 0, **{k: v for k, v in DEFAULTS.items() if k != 'behavior'}}, 15).hex() == GOLDEN_SEL15, 'selector15 载荷与实测不符'
    cfg = dict(DEFAULTS)
    cfg.update(rate=2, orient=5, behavior=0)
    assert pack_payload(cfg, 2).hex() == GOLDEN_SEL2, 'selector2 载荷与实测不符'
    print('SELFTEST_OK')


def cmd_read(iface):
    c = read_cfg(iface)
    if not c:
        print('READ_FAIL 设备在 3 次尝试内没有回有效的配置帧')
        return 3
    print('READ_OK behavior=%d rate=%d orient=%d sentence=%d fusion=%d canid=0x%X raw=%s'
          % (c['behavior'], c['rate'], c['orient'], c['sentence'], c['fusion'],
             c['canid'], c['raw'][:4].hex()))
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
PYEOF

# -----------------------------------------------------------------------------
# 0. 前置检查
# -----------------------------------------------------------------------------
hdr "0/7 环境检查  ($NAME v$VERSION)"

[ "$(id -u)" -eq 0 ] || [ "${MCTIMU_ALLOW_NONROOT:-0}" = "1" ] \
  || die "需要用 root 跑（会改 $DEPLOY 下的安装集和源码）"
ok "身份 uid=$(id -u)${MCTIMU_ALLOW_NONROOT:+（MCTIMU_ALLOW_NONROOT 已设，仅检查模式可用）}"

command -v python3 >/dev/null || die "缺少 python3"
PY_VER=$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')
[ -d "$DEPLOY" ] || die "找不到部署目录：$DEPLOY（用 --deploy 指定）"
ok "部署目录 $DEPLOY"

YAML="$DEPLOY/src/inference/robots/$ROBOT/robot.yaml"
DRV="$DEPLOY/src/imu/src/drivers/mct7123/mct7123_imu_driver.cpp"
[ -f "$YAML" ] || die "找不到 $YAML（机型写错了？--robot）"
[ -f "$DRV" ]  || die "找不到 $DRV"
ok "机型 $ROBOT：robot.yaml + mct7123 驱动都在"

SERVICE_YAML_ACTIVE=0
if [ -f "$SERVICE_YAML" ]; then
  if [ "$(readlink -f "$SERVICE_YAML")" != "$(readlink -f "$YAML")" ]; then
    SERVICE_YAML_ACTIVE=1
    ok "rp-server 配置 $SERVICE_YAML"
  else
    ok "rp-server 与部署目录共用同一份 robot.yaml"
  fi
elif [ "$SERVICE_YAML_EXPLICIT" -eq 1 ]; then
  die "找不到指定的 rp-server 配置：$SERVICE_YAML"
else
  warn "未找到 rp-server 配置，跳过同步：$SERVICE_YAML"
fi

if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet rp-server; then
  warn "rp-server 正在运行；写 IMU 寄存器前建议先 systemctl stop rp-server"
fi

if python3 "$IMPL" selftest >/dev/null 2>&1; then
  ok "配置帧打包自检通过（CRC + 两组实测载荷一致）"
else
  die "内嵌协议实现自检失败，拒绝继续（避免写坏 IMU）"
fi

say ""
say "目标状态：behavior=$TGT_BEHAVIOR (NWU/FLU)  rate=$TGT_RATE (500Hz)  orient=$TGT_ORIENT"
say "          robot.yaml imu 段 = canfd / $IFACE / MCT7123 / id=1"
say "          Python $PY_VER，ROS 编译环境自动识别 Jazzy/Humble"
if [ "$APPLY" -eq 0 ]; then
  say "模式：${C_Y}检查${C_0}（不改任何东西；去掉 --check 后执行）"
else
  say "模式：${C_R}执行${C_0}（会改寄存器 / YAML / 源码，并重新编译）"
fi

if [ "$RESTART_SERVICE" -eq 1 ] && [ "$APPLY" -eq 1 ] \
   && command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet rp-server; then
  say "    临时停止 rp-server，避免配置期间争用 IMU 和 CAN 接口"
  systemctl stop rp-server || warn "rp-server 停止失败，继续前请手工检查"
fi

# -----------------------------------------------------------------------------
# 1. CAN 口
# -----------------------------------------------------------------------------
hdr "1/7 CAN 口 $IFACE"

can_ready=0
if ip -br link show "$IFACE" >/dev/null 2>&1; then
  detail=$(ip -d link show "$IFACE" 2>/dev/null)
  is_fd=0
  printf '%s' "$detail" | grep -q 'can <FD>' && is_fd=1
  is_up=0
  printf '%s' "$detail" | grep -q 'state UP' && is_up=1
  bitrate=$(printf '%s' "$detail" | sed -n 's/.*bitrate \([0-9]*\).*/\1/p' | head -1)
  dbitrate=$(printf '%s' "$detail" | sed -n 's/.*dbitrate \([0-9]*\).*/\1/p' | head -1)
  say "    FD=$is_fd  UP=$is_up  bitrate=${bitrate:-?}  dbitrate=${dbitrate:-?}"

  if [ "$is_fd" -eq 1 ] && [ "$is_up" -eq 1 ] \
     && [ "${bitrate:-}" = "$TGT_BITRATE" ] && [ "${dbitrate:-}" = "$TGT_DBITRATE" ]; then
    ok "$IFACE 已就绪（FD / UP / ${TGT_BITRATE}/${TGT_DBITRATE}）"
    can_ready=1
  else
    warn "$IFACE 需要配置为 FD / UP / ${TGT_BITRATE}/${TGT_DBITRATE}"
    note_problem
    if [ "$APPLY" -eq 1 ]; then
      canup=""
      for candidate in "$DEPLOY/CanUp.sh" "$DEPLOY/tools/CanUp.sh" /home/robo/CanUp.sh /home/sunrise/CanUp.sh; do
        if [ -f "$candidate" ]; then
          canup="$candidate"
          break
        fi
      done
      if [ -n "$canup" ]; then
        say "    调用 $canup"
        bash "$canup" >/dev/null 2>&1 || warn "$canup 返回非 0"
      else
        say "    没有 CanUp.sh，手工拉起 500K/2M FD"
        ip link set "$IFACE" down 2>/dev/null
        ip link set "$IFACE" up type can bitrate "$TGT_BITRATE" sample-point 0.80 \
          dbitrate "$TGT_DBITRATE" dsample-point 0.80 fd on restart-ms 100 \
          || warn "ip link 配置失败（硬件不支持 FD？）"
      fi
      sleep 0.5
      detail=$(ip -d link show "$IFACE" 2>/dev/null)
      bitrate=$(printf '%s' "$detail" | sed -n 's/.*bitrate \([0-9]*\).*/\1/p' | head -1)
      dbitrate=$(printf '%s' "$detail" | sed -n 's/.*dbitrate \([0-9]*\).*/\1/p' | head -1)
      if printf '%s' "$detail" | grep -q 'can <FD>' \
         && printf '%s' "$detail" | grep -q 'state UP' \
         && [ "${bitrate:-}" = "$TGT_BITRATE" ] && [ "${dbitrate:-}" = "$TGT_DBITRATE" ]; then
        ok "$IFACE 已拉起"
        can_ready=1
        CHANGED=$((CHANGED + 1))
      else
        bad "$IFACE 仍然不可用，寄存器步骤会被跳过"
      fi
    fi
  fi
else
  bad "系统里没有 $IFACE"
  note_problem
fi

# -----------------------------------------------------------------------------
# 2. IMU 寄存器
# -----------------------------------------------------------------------------
hdr "2/7 MD7123 寄存器"

reg_ok=0
if [ "$SKIP_REG" -eq 1 ]; then
  warn "--skip-reg：跳过寄存器步骤（请自行确认 behavior=0 / rate=2 / orient=5）"
  reg_ok=1
elif [ "$can_ready" -ne 1 ]; then
  warn "CAN 口不可用，跳过寄存器读写"
  note_problem
else
  if pgrep -af 'inference_node' 2>/dev/null | grep -qv pgrep; then
    warn "推理节点正在运行：写寄存器会即时改变它的输入（不会崩，但要重启节点才干净）"
  fi
  say "    读回当前配置（最多 3 次尝试）…"
  out=$(python3 "$IMPL" read "$IFACE" 2>&1); rc=$?
  if [ $rc -ne 0 ] || ! printf '%s' "$out" | grep -q '^READ_OK'; then
    bad "读不到配置帧：$out"
    note_problem
  else
    say "    $out"
    cur_b=$(printf '%s' "$out" | sed -n 's/.*behavior=\([0-9]*\).*/\1/p')
    cur_r=$(printf '%s' "$out" | sed -n 's/.*rate=\([0-9]*\).*/\1/p')
    cur_o=$(printf '%s' "$out" | sed -n 's/.*orient=\([0-9]*\).*/\1/p')
    need=0
    [ "$cur_b" != "$TGT_BEHAVIOR" ] && need=1
    [ "$cur_r" != "$TGT_RATE" ]     && need=1
    [ "$cur_o" != "$TGT_ORIENT" ]   && need=1
    [ "$FORCE" -eq 1 ] && need=1

    if [ "$need" -eq 0 ]; then
      ok "寄存器已是目标值：behavior=$cur_b rate=$cur_r orient=$cur_o"
      reg_ok=1
    else
      warn "寄存器不符：behavior=$cur_b rate=$cur_r orient=$cur_o（目标 $TGT_BEHAVIOR/$TGT_RATE/$TGT_ORIENT）"
      note_problem
      if [ "$APPLY" -eq 1 ]; then
        say "    写 selector 15 (behavior=$TGT_BEHAVIOR)…"
        python3 "$IMPL" write "$IFACE" 15 "behavior=$TGT_BEHAVIOR" || warn "写入命令失败"
        sleep 0.6
        say "    写 selector 2 (rate=$TGT_RATE orient=$TGT_ORIENT behavior=$TGT_BEHAVIOR)…"
        python3 "$IMPL" write "$IFACE" 2 "rate=$TGT_RATE" "orient=$TGT_ORIENT" "behavior=$TGT_BEHAVIOR" || warn "写入命令失败"
        sleep 0.6
        out2=$(python3 "$IMPL" read "$IFACE" 2>&1)
        say "    回读：$out2"
        if printf '%s' "$out2" | grep -q "behavior=$TGT_BEHAVIOR rate=$TGT_RATE orient=$TGT_ORIENT"; then
          ok "寄存器写入并回读确认"
          reg_ok=1
          CHANGED=$((CHANGED + 1))
        else
          bad "回读与目标不一致，可能需要断电重上电后再试"
          note_problem
        fi
      fi
    fi
  fi
fi

# -----------------------------------------------------------------------------
# 3. robot.yaml
# -----------------------------------------------------------------------------
hdr "3/7 $ROBOT/robot.yaml 的 imu 段"

yaml_targets=("$YAML")
if [ "$SERVICE_YAML_ACTIVE" -eq 1 ]; then
  yaml_targets+=("$SERVICE_YAML")
fi

for yaml_path in "${yaml_targets[@]}"; do
  say "    处理配置 $yaml_path"
  yaml_out=$(python3 - "$yaml_path" "$APPLY" "$IFACE" <<'PYEOF'
import re, sys, shutil, time

path, apply_flag, iface = sys.argv[1], sys.argv[2] == '1', sys.argv[3]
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
PYEOF
  ); yaml_rc=$?

  printf '%s\n' "$yaml_out" | sed 's/^/    /'
  if [ $yaml_rc -ne 0 ]; then
    bad "robot.yaml 处理失败：$yaml_path"
    note_problem
  elif printf '%s' "$yaml_out" | grep -q '^RESULT ok'; then
    ok "imu 段已是目标值：$yaml_path"
  elif printf '%s' "$yaml_out" | grep -q '^RESULT changed='; then
    ok "imu 段已更新：$yaml_path"
    CHANGED=$((CHANGED + 1))
  else
    warn "imu 段需要修改（检查模式下未动）：$yaml_path"
    note_problem
  fi
done

# -----------------------------------------------------------------------------
# 4. 驱动源码
# -----------------------------------------------------------------------------
hdr "4/7 mct7123_imu_driver.cpp 轴变换"

drv_out=$(python3 - "$DRV" "$APPLY" <<'PYEOF'
import re, sys, shutil, time

path, apply_flag = sys.argv[1], sys.argv[2] == '1'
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
# 顺带把已经写死的 FRD→FLU 注释改成当前事实，避免下一个人误解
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
PYEOF
); drv_rc=$?

printf '%s\n' "$drv_out" | sed 's/^/    /'
if [ $drv_rc -ne 0 ]; then
  bad "驱动文件处理失败"
  note_problem
elif printf '%s' "$drv_out" | grep -q '^RESULT ok'; then
  ok "y/z、pitch/yaw 未做取反，与 behavior=0 配套"
elif printf '%s' "$drv_out" | grep -q '^RESULT changed='; then
  ok "已去掉 4 处 frd_to_flu_yz 取反（旧文件已备份）"
  CHANGED=$((CHANGED + 1))
else
  warn "驱动里仍是 frd_to_flu_yz 取反，与 behavior=0 冲突（检查模式下未动）"
  note_problem
fi

# -----------------------------------------------------------------------------
# 5. 编译
# -----------------------------------------------------------------------------
hdr "5/7 编译"

if [ "$DO_BUILD" -eq 0 ]; then
  warn "--no-build：跳过 colcon"
elif [ "$CHANGED" -eq 0 ]; then
  ok "本轮没有任何改动，不必重编"
elif [ "$APPLY" -eq 0 ]; then
  warn "检查模式下不编译"
else
  if [ -z "$ROS_SETUP" ]; then
    for candidate in /opt/ros/jazzy/setup.bash /opt/ros/humble/setup.bash; do
      if [ -f "$candidate" ]; then
        ROS_SETUP="$candidate"
        break
      fi
    done
  fi
  [ -f "$ROS_SETUP" ] || die "找不到 ROS setup.bash，请用 --ros-setup 指定"
  ok "ROS 环境 $ROS_SETUP"

  say "    colcon build --merge-install --packages-select roboparty_imu roboparty_inference"
  ( cd "$DEPLOY" \
    && set +u && . "$ROS_SETUP" && set -u \
    && colcon build --merge-install --base-paths src \
         --packages-select roboparty_imu roboparty_inference ) >"$TMPD/build.log" 2>&1
  if [ $? -eq 0 ]; then
    ok "编译通过（日志 $TMPD/build.log，退出后即删除）"
  else
    bad "编译失败，日志已留到 /tmp/mctimu_build.log，最后 20 行："
    cp "$TMPD/build.log" /tmp/mctimu_build.log 2>/dev/null
    tail -20 "$TMPD/build.log" | sed 's/^/      /'
    note_problem
  fi
fi

if [ "$RESTART_SERVICE" -eq 1 ]; then
  if [ "$APPLY" -eq 1 ] && command -v systemctl >/dev/null 2>&1; then
    if systemctl restart rp-server; then
      ok "rp-server 已重启"
    else
      bad "rp-server 重启失败"
      note_problem
    fi
  else
    warn "--restart-service 仅在执行模式下生效"
  fi
fi

# -----------------------------------------------------------------------------
# 6. 验帧率
# -----------------------------------------------------------------------------
hdr "6/7 帧率验证（3 秒）"

if [ "$can_ready" -ne 1 ]; then
  warn "CAN 口不可用，跳过"
else
  cnt=$(python3 "$IMPL" count "$IFACE" 3 2>&1)
  say "    $cnt"
  hz=$(printf '%s' "$cnt" | sed -n 's/.*=> \([0-9]*\)Hz.*/\1/p')
  if [ -n "${hz:-}" ] && [ "$hz" -ge 400 ]; then
    ok "0x181/0x182 在 ${hz}Hz 上下，符合 500Hz 配置"
  elif [ -n "${hz:-}" ] && [ "$hz" -gt 0 ]; then
    bad "只有 ${hz}Hz，明显低于 500Hz：检查 behavior/rate 或 CAN 带宽"
    note_problem
  else
    bad "3 秒内没有收到 0x181/0x182：寄存器没写进去 / IMU 没上电 / CAN 口接错"
    note_problem
  fi
fi

# -----------------------------------------------------------------------------
# 7. 汇总
# -----------------------------------------------------------------------------
hdr "7/7 汇总"

if [ "$PROBLEMS" -eq 0 ] && [ "$CHANGED" -eq 0 ]; then
  ok "全部已是目标状态，什么都没改"
elif [ "$PROBLEMS" -eq 0 ]; then
  ok "改动 $CHANGED 处，全部验证通过"
elif [ "$APPLY" -eq 0 ]; then
  warn "$PROBLEMS 项不符合目标，当前是检查模式，去掉 --check 后执行"
else
  bad "$PROBLEMS 项未能自动修好，见上面的 ✗"
fi

say ""
say "手工复核（可选）："
say "  ① 站直静止时重力应指向 -Z（打印结果里第三个数应 ≈ -1.00）："
say "     python3 -c 'import sys;sys.path.insert(0,\"$DEPLOY/install/lib/python${PY_VER}/site-packages\");import imu_py,time;im=imu_py.IMUDriver.create_imu(imu_id=1,interface_type=\"canfd\",interface=\"$IFACE\",imu_type=\"MCT7123\",baudrate=921600);time.sleep(1);w,x,y,z=im.get_quat();print(\"gravity_b=\",[round(-2*(x*z+w*y),2),round(-2*(y*z-w*x),2),round(-(w*w-x*x-y*y+z*z),2)])'"
say "  ② 看 /imu 话题：source $DEPLOY/install/setup.bash && ros2 topic hz /imu/data"
say "  ③ 回滚：把 *.bak.mctimu.* 覆盖回去，再运行 start_robot.sh 重新编译"
say ""
say "注意：behavior 存在 IMU 内部。换 IMU、刷固件、恢复出厂都会回到 1(NED/FRD)，"
say "      那时驱动必须重新加回 y/z 取反，否则姿态整体翻 180°。"

if [ "$PROBLEMS" -gt 0 ]; then
  [ "$APPLY" -eq 0 ] && exit 2
  exit 1
fi
exit 0
}

case "${1:-}" in
    -h|--help|"")
        usage
        ;;
    hipnuc)
        MODE=hipnuc
        shift
        if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
            usage
        fi
        ;;
    mct7123|mct)
        MODE=mct7123
        shift
        ;;
    *)
        echo "错误：必须指定 IMU 型号，仅支持 hipnuc 或 mct7123" >&2
        usage 2
        ;;
esac

if [ "$MODE" = "mct7123" ]; then
    run_mct7123 "$@"
fi

CAN_IF=${1:-"can_imu"}
DEFAULT_BITRATE=500000

echo "================================================="
echo "  HiPNUC IMU 配置修改脚本"
echo "  当前使用接口: ${CAN_IF}"
echo "================================================="

# 尝试切换总线波特率为 500k
echo "[0/4] 正在将 ${CAN_IF} 设为 ${DEFAULT_BITRATE} bps 以连接出厂态 IMU..."
sudo ip link set ${CAN_IF} down 2>/dev/null || true
sudo ip link set ${CAN_IF} up type can bitrate ${DEFAULT_BITRATE} 2>/dev/null
if [ $? -ne 0 ]; then
    echo "[错误] 无法配置 ${CAN_IF}，请确保设备存在并具有 root 权限。"
    exit 1
fi
echo "[提示] CAN 接口已切换为 ${DEFAULT_BITRATE} bps。"
sleep 1

if ! command -v cansend &> /dev/null; then
    echo "[错误] 未找到 'cansend' 命令。请先安装 can-utils。"
    echo "Ubuntu/Debian 运行: sudo apt-get install can-utils"
    exit 1
fi

echo "[1/4] 配置IMU参数..."

cansend ${CAN_IF} 0CEF0808#4601060005000000
if [ $? -ne 0 ]; then
    echo "[错误] CAN 报文发送失败，请检查 ${CAN_IF} 接口是否处于 UP 状态且波特率匹配当前 IMU。"
    exit 1
fi
sleep 0.5 

cansend ${CAN_IF} 0CEF0808#4101060000000000
if [ $? -ne 0 ]; then
    echo "[错误] CAN 报文发送失败，请检查 ${CAN_IF} 接口是否处于 UP 状态且波特率匹配当前 IMU。"
    exit 1
fi
sleep 0.5 

cansend ${CAN_IF} 0CEF0808#3D01060000000000
if [ $? -ne 0 ]; then
    echo "[错误] CAN 报文发送失败，请检查 ${CAN_IF} 接口是否处于 UP 状态且波特率匹配当前 IMU。"
    exit 1
fi
sleep 0.5 

echo "[2/4] 发送修改波特率为 1M 指令..."

cansend ${CAN_IF} 0CEF0808#9A00060000000000
if [ $? -ne 0 ]; then
    echo "[错误] CAN 报文发送失败，请检查 ${CAN_IF} 接口是否处于 UP 状态且波特率匹配当前 IMU。"
    exit 1
fi
sleep 0.5 

echo "[3/4] 发送保存配置指令..."
cansend ${CAN_IF} 0CEF0808#0000060000000000
sleep 1.0 

echo "[4/4] 发送设备复位指令..."
cansend ${CAN_IF} 0CEF0808#00000600FF000000
sleep 1.5 

echo "================================================="
echo "[成功] IMU 指令下发完毕！"
echo "IMU 现在应该已经以 1Mbps 的波特率运行。"
echo ""
echo "!!! 请注意 !!!"
echo "你的主机 ${CAN_IF} 接口仍停留在旧的波特率。"
echo "请手动运行以下命令，将主机的 CAN 接口切换到 1M："
echo "  sudo ip link set ${CAN_IF} down"
echo "  sudo ip link set ${CAN_IF} up type can bitrate 1000000"
echo "================================================="
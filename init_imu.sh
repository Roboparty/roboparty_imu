#!/bin/bash

# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 Luo1imasi
# Copyright (C) 2026 wentywenty
# Copyright (C) 2026 dgldgl
# IMU configuration entry point: HiPNUC (J1939) / MCT7123 (CAN FD)

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

usage() {
    cat <<'EOF'
Unified IMU initialization script

Usage:
  ./init_imu.sh hipnuc [can_interface]  Configure HiPNUC (default can_imu)
  ./init_imu.sh mct7123 [options]       Initialize MCT7123 (CAN FD)
  ./init_imu.sh --help                  Show this help

Common MCT7123 options:
  --iface can4         CAN FD interface, default can4
  --deploy PATH        Deployment directory, auto-detected by default
  --service-yaml PATH  robot.yaml used by rp-server, default /opt/roboparty/share/roboparty_inference/robots/rpo/robot.yaml
  --ros-setup PATH      ROS setup.bash, jazzy/humble auto-detected by default
  --robot rpo          Robot model, default rpo
  --restart-service    Restart rp-server.service when done
  --check              Check only, change nothing
  --no-build           Update the configuration only, skip colcon
  --skip-reg           Skip IMU register read/write
  --force              Write registers even if they already match
  --help               Show this help

Examples:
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

TGT_BEHAVIOR=0
TGT_RATE=2
TGT_ORIENT=5
TGT_MASK=1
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
    *)            die "Unknown argument: $1 (see --help for usage)" ;;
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
find_tool() {
  local _cand
  for _cand in "$SCRIPT_DIR/$1" "$SCRIPT_DIR/scripts/$1"; do
    if [ -f "$_cand" ]; then printf '%s\n' "$_cand"; return 0; fi
  done
  die "$1 not found (expected next to init_imu.sh or under scripts/)"
}
IMPL=$(find_tool mct7123_config.py) || exit 1
PATCH=$(find_tool mct7123_patch.py) || exit 1


hdr "0/7 Environment  ($NAME v$VERSION)"

[ "$(id -u)" -eq 0 ] || [ "${MCTIMU_ALLOW_NONROOT:-0}" = "1" ] \
  || die "Must run as root (modifies the install set and sources under $DEPLOY)"
ok "Identity uid=$(id -u)${MCTIMU_ALLOW_NONROOT:+ (MCTIMU_ALLOW_NONROOT is set, check mode only)}"

command -v python3 >/dev/null || die "python3 is missing"
PY_VER=$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')
[ -d "$DEPLOY" ] || die "Deployment directory not found: $DEPLOY (use --deploy)"
ok "Deployment directory $DEPLOY"

YAML="$DEPLOY/src/inference/robots/$ROBOT/robot.yaml"
DRV="$DEPLOY/src/imu/src/drivers/mct7123/mct7123_imu_driver.cpp"
[ -f "$YAML" ] || die "$YAML not found (wrong model? --robot)"
[ -f "$DRV" ]  || die "$DRV not found"
ok "Model $ROBOT: robot.yaml and the mct7123 driver are present"

SERVICE_YAML_ACTIVE=0
if [ -f "$SERVICE_YAML" ]; then
  if [ "$(readlink -f "$SERVICE_YAML")" != "$(readlink -f "$YAML")" ]; then
    SERVICE_YAML_ACTIVE=1
    ok "rp-server configuration $SERVICE_YAML"
  else
    ok "rp-server shares robot.yaml with the deployment directory"
  fi
elif [ "$SERVICE_YAML_EXPLICIT" -eq 1 ]; then
  die "rp-server configuration not found: $SERVICE_YAML"
else
  warn "rp-server configuration not found, sync skipped: $SERVICE_YAML"
fi

if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet rp-server; then
  warn "rp-server is running; consider 'systemctl stop rp-server' before writing IMU registers"
fi

if python3 "$IMPL" selftest >/dev/null 2>&1; then
  ok "Config frame packing self-test passed (CRC and target selector=0 payload match)"
else
  die "Config tool self-test failed (mct7123_config.py selftest), refusing to continue (avoids corrupting the IMU)"
fi

say ""
say "Target state: behavior=$TGT_BEHAVIOR (NWU/FLU)  rate=$TGT_RATE (500Hz)  orient=$TGT_ORIENT  mask=$TGT_MASK (1 core)"
say "              robot.yaml imu section = canfd / $IFACE / MCT7123 / id=1"
say "              Python $PY_VER, ROS environment jazzy/humble auto-detected"
if [ "$APPLY" -eq 0 ]; then
  say "Mode: ${C_Y}check${C_0} (changes nothing; run without --check to apply)"
else
  say "Mode: ${C_R}apply${C_0} (writes registers / YAML / sources and rebuilds)"
fi

if [ "$RESTART_SERVICE" -eq 1 ] && [ "$APPLY" -eq 1 ] \
   && command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet rp-server; then
  say "    Stopping rp-server temporarily to avoid contention for the IMU and the CAN interface"
  systemctl stop rp-server || warn "Failed to stop rp-server, check manually before continuing"
fi


hdr "1/7 CAN interface $IFACE"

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
    ok "$IFACE is ready (FD / UP / ${TGT_BITRATE}/${TGT_DBITRATE})"
    can_ready=1
  else
    warn "$IFACE must be configured as FD / UP / ${TGT_BITRATE}/${TGT_DBITRATE}"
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
        say "    Running $canup"
        bash "$canup" >/dev/null 2>&1 || warn "$canup returned non-zero"
      else
        say "    CanUp.sh not found, bringing up 500K/2M FD manually"
        ip link set "$IFACE" down 2>/dev/null
        ip link set "$IFACE" up type can bitrate "$TGT_BITRATE" sample-point 0.80 \
          dbitrate "$TGT_DBITRATE" dsample-point 0.80 fd on restart-ms 100 \
          || warn "ip link configuration failed (no FD support?)"
      fi
      sleep 0.5
      detail=$(ip -d link show "$IFACE" 2>/dev/null)
      bitrate=$(printf '%s' "$detail" | sed -n 's/.*bitrate \([0-9]*\).*/\1/p' | head -1)
      dbitrate=$(printf '%s' "$detail" | sed -n 's/.*dbitrate \([0-9]*\).*/\1/p' | head -1)
      if printf '%s' "$detail" | grep -q 'can <FD>' \
         && printf '%s' "$detail" | grep -q 'state UP' \
         && [ "${bitrate:-}" = "$TGT_BITRATE" ] && [ "${dbitrate:-}" = "$TGT_DBITRATE" ]; then
        ok "$IFACE is up"
        can_ready=1
        CHANGED=$((CHANGED + 1))
      else
        bad "$IFACE is still unavailable, the register step will be skipped"
      fi
    fi
  fi
else
  bad "$IFACE does not exist on this system"
  note_problem
fi


hdr "2/7 MD7123 registers"

reg_ok=0
if [ "$SKIP_REG" -eq 1 ]; then
  warn "--skip-reg: register step skipped (verify behavior=$TGT_BEHAVIOR / rate=$TGT_RATE / orient=$TGT_ORIENT / mask=$TGT_MASK yourself)"
  reg_ok=1
elif [ "$can_ready" -ne 1 ]; then
  warn "CAN interface unavailable, register read/write skipped"
  note_problem
else
  if pgrep -af 'inference_node' 2>/dev/null | grep -qv pgrep; then
    warn "The inference node is running: writing registers changes its input immediately (it will not crash, but restart the node afterwards)"
  fi
  say "    Reading current configuration (up to 3 attempts)..."
  out=$(python3 "$IMPL" read "$IFACE" 2>&1); rc=$?
  if [ $rc -ne 0 ] || ! printf '%s' "$out" | grep -q '^READ_OK'; then
    bad "Cannot read the config frame: $out"
    note_problem
  else
    say "    $out"
    cur_b=$(printf '%s' "$out" | sed -n 's/.*behavior=\([0-9]*\).*/\1/p')
    cur_r=$(printf '%s' "$out" | sed -n 's/.*rate=\([0-9]*\).*/\1/p')
    cur_o=$(printf '%s' "$out" | sed -n 's/.*orient=\([0-9]*\).*/\1/p')
    cur_m=$(printf '%s' "$out" | sed -n 's/.*mask=\([0-9]*\).*/\1/p')
    need=0
    [ "$cur_b" != "$TGT_BEHAVIOR" ] && need=1
    [ "$cur_r" != "$TGT_RATE" ]     && need=1
    [ "$cur_o" != "$TGT_ORIENT" ]   && need=1
    [ "$cur_m" != "$TGT_MASK" ]     && need=1
    [ "$FORCE" -eq 1 ] && need=1

    if [ "$need" -eq 0 ]; then
      ok "Registers already match: behavior=$cur_b rate=$cur_r orient=$cur_o mask=$cur_m"
      reg_ok=1
    else
      warn "Registers differ: behavior=$cur_b rate=$cur_r orient=$cur_o mask=$cur_m (target $TGT_BEHAVIOR/$TGT_RATE/$TGT_ORIENT/$TGT_MASK)"
      note_problem
      if [ "$APPLY" -eq 1 ]; then
        say "    Writing full configuration with selector 0 (rate=$TGT_RATE orient=$TGT_ORIENT mask=$TGT_MASK behavior=$TGT_BEHAVIOR)..."
        python3 "$IMPL" write "$IFACE" 0 "rate=$TGT_RATE" "orient=$TGT_ORIENT" "mask=$TGT_MASK" "behavior=$TGT_BEHAVIOR" || warn "Write command failed"
        sleep 0.6
        out2=$(python3 "$IMPL" read "$IFACE" 2>&1)
        say "    Read back: $out2"
        if printf '%s' "$out2" | grep -q "behavior=$TGT_BEHAVIOR rate=$TGT_RATE orient=$TGT_ORIENT mask=$TGT_MASK"; then
          ok "Registers written and confirmed by read-back"
          reg_ok=1
          CHANGED=$((CHANGED + 1))
        else
          bad "Read-back does not match the target; power-cycle the IMU and retry"
          note_problem
        fi
      fi
    fi
  fi
fi

hdr "3/7 imu section of $ROBOT/robot.yaml"

yaml_targets=("$YAML")
if [ "$SERVICE_YAML_ACTIVE" -eq 1 ]; then
  yaml_targets+=("$SERVICE_YAML")
fi

for yaml_path in "${yaml_targets[@]}"; do
  say "    Processing $yaml_path"
  yaml_out=$(python3 "$PATCH" yaml "$yaml_path" "$APPLY" "$IFACE"); yaml_rc=$?

  printf '%s\n' "$yaml_out" | sed 's/^/    /'
  if [ $yaml_rc -ne 0 ]; then
    bad "Failed to process robot.yaml: $yaml_path"
    note_problem
  elif printf '%s' "$yaml_out" | grep -q '^RESULT ok'; then
    ok "imu section already matches: $yaml_path"
  elif printf '%s' "$yaml_out" | grep -q '^RESULT changed='; then
    ok "imu section updated: $yaml_path"
    CHANGED=$((CHANGED + 1))
  else
    warn "imu section needs changes (not modified in check mode): $yaml_path"
    note_problem
  fi
done


hdr "4/7 mct7123_imu_driver.cpp axis conversion"

drv_out=$(python3 "$PATCH" driver "$DRV" "$APPLY"); drv_rc=$?

printf '%s\n' "$drv_out" | sed 's/^/    /'
if [ $drv_rc -ne 0 ]; then
  bad "Failed to process the driver file"
  note_problem
elif printf '%s' "$drv_out" | grep -q '^RESULT ok'; then
  ok "y/z and pitch/yaw are not negated, matching behavior=0"
elif printf '%s' "$drv_out" | grep -q '^RESULT changed='; then
  ok "Removed 4 frd_to_flu_yz negations (old file backed up)"
  CHANGED=$((CHANGED + 1))
else
  warn "Driver still negates with frd_to_flu_yz, which conflicts with behavior=0 (not modified in check mode)"
  note_problem
fi


hdr "5/7 Build"

if [ "$DO_BUILD" -eq 0 ]; then
  warn "--no-build: skipping colcon"
elif [ "$CHANGED" -eq 0 ]; then
  ok "Nothing changed in this run, no rebuild needed"
elif [ "$APPLY" -eq 0 ]; then
  warn "No build in check mode"
else
  if [ -z "$ROS_SETUP" ]; then
    for candidate in /opt/ros/jazzy/setup.bash /opt/ros/humble/setup.bash; do
      if [ -f "$candidate" ]; then
        ROS_SETUP="$candidate"
        break
      fi
    done
  fi
  [ -f "$ROS_SETUP" ] || die "ROS setup.bash not found, specify it with --ros-setup"
  ok "ROS environment $ROS_SETUP"

  say "    colcon build --merge-install --packages-select roboparty_imu roboparty_inference"
  ( cd "$DEPLOY" \
    && set +u && . "$ROS_SETUP" && set -u \
    && colcon build --merge-install --base-paths src \
         --packages-select roboparty_imu roboparty_inference ) >"$TMPD/build.log" 2>&1
  if [ $? -eq 0 ]; then
    ok "Build passed (log $TMPD/build.log, deleted on exit)"
  else
    bad "Build failed, log saved to /tmp/mctimu_build.log, last 20 lines:"
    cp "$TMPD/build.log" /tmp/mctimu_build.log 2>/dev/null
    tail -20 "$TMPD/build.log" | sed 's/^/      /'
    note_problem
  fi
fi

if [ "$RESTART_SERVICE" -eq 1 ]; then
  if [ "$APPLY" -eq 1 ] && command -v systemctl >/dev/null 2>&1; then
    if systemctl restart rp-server; then
      ok "rp-server restarted"
    else
      bad "rp-server restart failed"
      note_problem
    fi
  else
    warn "--restart-service only takes effect in apply mode"
  fi
fi

hdr "6/7 Frame rate check (3 s)"

if [ "$can_ready" -ne 1 ]; then
  warn "CAN interface unavailable, skipped"
else
  cnt=$(python3 "$IMPL" count "$IFACE" 3 2>&1)
  say "    $cnt"
  hz=$(printf '%s' "$cnt" | sed -n 's/.*=> \([0-9]*\)Hz.*/\1/p')
  if [ -n "${hz:-}" ] && [ "$hz" -ge 400 ]; then
    ok "0x181/0x182 at about ${hz}Hz, consistent with the 500Hz setting"
  elif [ -n "${hz:-}" ] && [ "$hz" -gt 0 ]; then
    bad "Only ${hz}Hz, well below 500Hz: check behavior/rate or the CAN bandwidth"
    note_problem
  else
    bad "No 0x181/0x182 frames within 3 s: registers not written / IMU not powered / CAN interface miswired"
    note_problem
  fi
fi

hdr "7/7 Summary"

if [ "$PROBLEMS" -eq 0 ] && [ "$CHANGED" -eq 0 ]; then
  ok "Everything already matches the target, nothing changed"
elif [ "$PROBLEMS" -eq 0 ]; then
  ok "$CHANGED change(s) made, all verified"
elif [ "$APPLY" -eq 0 ]; then
  warn "$PROBLEMS item(s) do not match the target; check mode is active, run without --check to apply"
else
  bad "$PROBLEMS item(s) could not be fixed automatically, see the ✗ lines above"
fi

say ""
say "Manual verification (optional):"
say "  1) Standing still upright, gravity should point to -Z (the third value should be about -1.00):"
say "     python3 -c 'import sys;sys.path.insert(0,\"$DEPLOY/install/lib/python${PY_VER}/site-packages\");import imu_py,time;im=imu_py.IMUDriver.create_imu(imu_id=1,interface_type=\"canfd\",interface=\"$IFACE\",imu_type=\"MCT7123\",baudrate=921600);time.sleep(1);w,x,y,z=im.get_quat();print(\"gravity_b=\",[round(-2*(x*z+w*y),2),round(-2*(y*z-w*x),2),round(-(w*w-x*x-y*y+z*z),2)])'"
say "  2) Check the /imu topic: source $DEPLOY/install/setup.bash && ros2 topic hz /imu/data"
say "  3) Rollback: copy the *.bak.mctimu.* files back, then run start_robot.sh to rebuild"
say ""
say "Note: behavior is stored inside the IMU. Replacing the IMU, flashing firmware or a factory reset"
say "      restores 1 (NED/FRD); the driver must then negate y/z again, or the attitude flips by 180 degrees."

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
        echo "Error: an IMU model is required, only hipnuc or mct7123 is supported" >&2
        usage 2
        ;;
esac

if [ "$MODE" = "mct7123" ]; then
    run_mct7123 "$@"
fi

CAN_IF=${1:-"can_imu"}
DEFAULT_BITRATE=500000

echo "================================================="
echo "  HiPNUC IMU configuration script"
echo "  Interface in use: ${CAN_IF}"
echo "================================================="

echo "[0/4] Setting ${CAN_IF} to ${DEFAULT_BITRATE} bps to reach the IMU in its factory state..."
sudo ip link set ${CAN_IF} down 2>/dev/null || true
sudo ip link set ${CAN_IF} up type can bitrate ${DEFAULT_BITRATE} 2>/dev/null
if [ $? -ne 0 ]; then
    echo "[Error] Cannot configure ${CAN_IF}. Make sure the device exists and you have root privileges."
    exit 1
fi
echo "[Info] CAN interface switched to ${DEFAULT_BITRATE} bps."
sleep 1

if ! command -v cansend &> /dev/null; then
    echo "[Error] 'cansend' command not found. Please install can-utils first."
    echo "On Ubuntu/Debian run: sudo apt-get install can-utils"
    exit 1
fi

echo "[1/4] Configuring IMU parameters..."

cansend ${CAN_IF} 0CEF0808#4601060005000000
if [ $? -ne 0 ]; then
    echo "[Error] CAN frame send failed. Check that ${CAN_IF} is UP and its bit rate matches the IMU."
    exit 1
fi
sleep 0.5 

cansend ${CAN_IF} 0CEF0808#4101060000000000
if [ $? -ne 0 ]; then
    echo "[Error] CAN frame send failed. Check that ${CAN_IF} is UP and its bit rate matches the IMU."
    exit 1
fi
sleep 0.5 

cansend ${CAN_IF} 0CEF0808#3D01060000000000
if [ $? -ne 0 ]; then
    echo "[Error] CAN frame send failed. Check that ${CAN_IF} is UP and its bit rate matches the IMU."
    exit 1
fi
sleep 0.5 

echo "[2/4] Sending the command to change the bit rate to 1M..."

cansend ${CAN_IF} 0CEF0808#9A00060000000000
if [ $? -ne 0 ]; then
    echo "[Error] CAN frame send failed. Check that ${CAN_IF} is UP and its bit rate matches the IMU."
    exit 1
fi
sleep 0.5 

echo "[3/4] Sending the save-configuration command..."
cansend ${CAN_IF} 0CEF0808#0000060000000000
sleep 1.0 

echo "[4/4] Sending the device reset command..."
cansend ${CAN_IF} 0CEF0808#00000600FF000000
sleep 1.5 

echo "================================================="
echo "[Done] IMU commands sent."
echo "The IMU should now be running at 1Mbps."
echo ""
echo "!!! Note !!!"
echo "The host ${CAN_IF} interface is still at the old bit rate."
echo "Run the following commands manually to switch the host CAN interface to 1M:"
echo "  sudo ip link set ${CAN_IF} down"
echo "  sudo ip link set ${CAN_IF} up type can bitrate 1000000"
echo "================================================="

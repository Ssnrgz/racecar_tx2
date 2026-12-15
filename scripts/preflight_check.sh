#!/usr/bin/env bash
# Pre-flight hardware & runtime verification for Jetson TX2 1/10 Ackermann Racecar.
# Run on the TX2 host or inside the Docker container before launching autonomy.
set -euo pipefail

PASS=0
WARN=0
FAIL=0

ok()   { echo -e "  [OK]   $1"; PASS=$((PASS + 1)); }
warn() { echo -e "  [WARN] $1"; WARN=$((WARN + 1)); }
fail() { echo -e "  [FAIL] $1"; FAIL=$((FAIL + 1)); }

echo "=== 1. Hardware Serial Devices (/dev/serial/by-id) ==="
check_dev() {
  local label="$1"
  local pattern="$2"
  if ls /dev/serial/by-id/*${pattern}* >/dev/null 2>&1; then
    local target
    target=$(readlink -f /dev/serial/by-id/*${pattern}* | head -n 1)
    ok "${label} detected (${target})"
  else
    fail "${label} NOT found (pattern: *${pattern}*)"
  fi
}

check_dev "VESC Motor Controller" "STMicroelectronics_ChibiOS"
check_dev "RPLIDAR A2 (CP2102)"   "Silicon_Labs_CP2102"
check_dev "BNO055 IMU 0 (FTDI)"   "FTDI_FT232R_USB_UART_B003AGB1"
check_dev "BNO055 IMU 1 (FTDI)"   "FTDI_FT232R_USB_UART_A50285BI"

echo ""
echo "=== 2. Jetson TX2 Compute & Clocks ==="
if [ -r /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq ]; then
  cur_khz=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq)
  max_khz=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq)
  if [ "$cur_khz" -ge "$((max_khz - 50000))" ]; then
    ok "CPU0 at max clock (${cur_khz} kHz) — jetson_clocks active"
  else
    warn "CPU0 at ${cur_khz}/${max_khz} kHz — run 'sudo jetson_clocks' on TX2 host"
  fi
fi

if [ -r /sys/devices/virtual/thermal/thermal_zone0/temp ]; then
  temp_mc=$(cat /sys/devices/virtual/thermal/thermal_zone0/temp)
  temp_c=$((temp_mc / 1000))
  if [ "$temp_c" -lt 75 ]; then
    ok "SoC temperature normal (${temp_c} C)"
  else
    warn "SoC temperature elevated (${temp_c} C)"
  fi
fi

echo ""
echo "=== 3. ROS 2 Domain Isolation ==="
if [ "${ROS_DOMAIN_ID:-}" = "17" ]; then
  ok "ROS_DOMAIN_ID=17 (isolated from shared lab Wi-Fi)"
else
  warn "ROS_DOMAIN_ID is '${ROS_DOMAIN_ID:-unset}' (recommended: export ROS_DOMAIN_ID=17)"
fi

if pgrep -f "klavye" >/dev/null 2>&1; then
  warn "Manual teleop ('klavye') is running — close it before Nav2 (command_gate manual priority)"
else
  ok "No manual teleop lock active"
fi

echo ""
echo "Summary: ${PASS} OK, ${WARN} WARN, ${FAIL} FAIL"
[ "$FAIL" -eq 0 ]

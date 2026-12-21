#!/bin/sh
# rt_sil_check.sh - real-time SIL integration check: tms-ecu and plant-node
# as two processes over a CAN bus (simulated UDP bus or SocketCAN).
#
#   scripts/rt_sil_check.sh BUILD_DIR udp            # no privileges needed
#   scripts/rt_sil_check.sh BUILD_DIR socketcan vcan0 # needs vcan0 up
#
# Runs 40 s of track_hot with the MPC controller. The plant goes silent at
# 30 s. PASS needs: ECU reaches NORMAL, plant receives ECU commands, then the
# ECU detects the silence (BMS timeout) and goes DEGRADED with limp limits.
# POSIX sh only, so it runs on QNX as well.
set -u
B=${1:?build dir}
KIND=${2:-udp}
IF=${3:-vcan0}
CTRL=${CTRL:-mpc}
if [ "$KIND" = udp ]; then
  PORT=$((40000 + ($$ % 500) * 8))
  ECU_BUS="udp:$PORT:0"; PN_BUS="udp:$PORT:1"
else
  ECU_BUS="socketcan:$IF"; PN_BUS="socketcan:$IF"
fi
OUT=${TMPDIR:-/tmp}/rt_sil_$$
mkdir -p "$OUT"
"$B/tms-ecu" --bus "$ECU_BUS" --ctrl "$CTRL" --duration 42 >"$OUT/ecu.log" 2>&1 &
ECU=$!
sleep 1
"$B/plant-node" --bus "$PN_BUS" --scenario track_hot --duration 40 --silent-after 30 \
  --csv "$OUT/plant.csv" >"$OUT/plant.log" 2>&1
wait $ECU
fail=0
check() { if eval "$2"; then echo "PASS  $1"; else echo "FAIL  $1"; fail=1; fi; }
mode_at_25=$(awk -F, 'int($1)==25{print $10}' "$OUT/plant.csv")
q_at_25=$(awk -F, 'int($1)==25{print ($5>0)?"cool":"none"}' "$OUT/plant.csv")
check "ECU in NORMAL at 25 s (plant saw mode 2)" '[ "$mode_at_25" = 2 ]'
check "plant receives a cooling command at 25 s" '[ "$q_at_25" = cool ]'
faults=$(sed -n 's/.*final mode=3 faults=\(0x[0-9a-f]*\).*/\1/p' "$OUT/ecu.log")
check "ECU detected the silent bus (BMS timeout bit 0x0020)" '[ -n "$faults" ] && [ $(( faults & 32 )) -ne 0 ]'
check "ECU went DEGRADED with 40 kW limp limit" 'grep -q "mode=3 .*dis=  40.0 chg=   0.0" "$OUT/ecu.log"'
check "no task overruns" '! grep -E "overruns [1-9]" "$OUT/ecu.log" >/dev/null'
echo "logs in $OUT"
[ $fail -eq 0 ] && echo "RT SIL ($KIND): PASS" || echo "RT SIL ($KIND): FAIL"
exit $fail

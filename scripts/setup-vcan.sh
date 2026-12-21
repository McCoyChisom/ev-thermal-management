#!/bin/sh
# setup-vcan.sh - create and bring up the virtual CAN interface on Linux.
# Run with sudo. On QNX use the cluster's can-stack.sh instead (docs/rtos.md).
set -e
IF=${1:-vcan0}
modprobe vcan
ip link show "$IF" >/dev/null 2>&1 || ip link add dev "$IF" type vcan
ip link set up "$IF"
ip -details link show "$IF"

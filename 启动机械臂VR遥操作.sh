#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
mkdir -p openarm_vr/log
if ! pgrep -f '[p]ython.*-m openarm_vr.receiver' >/dev/null; then
  nohup bash 启动VR接收端.sh > openarm_vr/log/receiver_server.log 2>&1 &
fi
exec bash 启动机械臂Pinocchio规划.sh --vr "$@"

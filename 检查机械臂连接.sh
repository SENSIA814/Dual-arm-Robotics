#!/usr/bin/env bash
# Run on the PC; the OpenArm connection check runs on the S600 over SSH.
set -euo pipefail
batch_options=()
case "${1:-}" in
  '') ;;
  --batch) batch_options=(-o BatchMode=yes); shift ;;
  --help|-h)
    echo '在 PC 终端运行此脚本，它会通过 SSH 调用 S600 上的机械臂连接检查。'
    echo '如提示密码，请输入 sunrise 用户的 S600 SSH 密码。'
    echo '检查只读取电机状态，不改变使能状态。'
    exit 0 ;;
  *) echo '用法：检查机械臂连接.sh [--batch|--help]' >&2; exit 2 ;;
esac
(( $# == 0 )) || { echo '参数过多' >&2; exit 2; }
echo '正在从 PC 连接 S600（sunrise@192.168.1.135），检查双臂反馈……'
exec ssh -T \
  -o ControlPath=/tmp/openarm_s600_ssh_control \
  -o ControlMaster=auto -o ControlPersist=1800 \
  -o ConnectTimeout=8 -o ServerAliveInterval=3 -o ServerAliveCountMax=2 \
  -o StrictHostKeyChecking=yes "${batch_options[@]}" \
  sunrise@192.168.1.135 \
  'cd /home/sunrise/openarm_s600 && ./check_connection.sh'

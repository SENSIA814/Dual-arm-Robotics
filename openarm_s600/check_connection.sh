#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"
exec 9>"$root/.driver.lock"
flock -n 9 || { echo 'An OpenArm driver/check is already running' >&2; exit 1; }
mkdir -p "$root/log"
python3 "$root/configure_can.py" --apply > "$root/log/can_configuration.json"
mapfile -t ports < <(python3 -c 'from configure_can import identify; print("\n".join(p["interface"] for p in identify()))')
(( ${#ports[@]} == 2 )) || exit 1
status=0
for port in "${ports[@]}"; do
  "$root/build_native/connection_probe" "$port" > "$root/log/check_${port}.json" || status=1
done
python3 - "${ports[@]}" <<'PY'
import json
import sys
from pathlib import Path
for port in sys.argv[1:]:
    file = Path('log') / f'check_{port}.json'
    if not file.stat().st_size:
        print(f'{port}: 检查失败，请查看终端错误')
        continue
    result = json.loads(file.read_text())
    print(f"{port}: {result['received_motors']}/8 个电机有新反馈，总线正常={result['bus_healthy']}，通过={result['ok']}")
    for m in result['motors']:
        print(f"  电机 {m['id']}: 状态={m['status']}，使能={m['enabled']}，角度={m['position_rad']} rad")
PY
exit "$status"

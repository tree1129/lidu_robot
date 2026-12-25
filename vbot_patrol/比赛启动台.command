#!/bin/zsh
set -eu
cd "$(dirname "$0")"
url=http://127.0.0.1:8798/
if curl --noproxy '*' --max-time 2 -fs "$url" | grep -q '丽都巡检 · 比赛启动台'; then
  open "$url"
  exit 0
fi
# Use a private, temporary SSH master for the read-only checks. No credentials on disk.
linkdir="$(mktemp -d /tmp/lidu-race.XXXXXXXX)"
export LIDU_SSH_SOCKET="$linkdir/ssh"
target="vbot@$(/usr/bin/python3 -B -c 'from vbot_link import IP; print(IP)')"
args=(-o HostKeyAlias=lidu-datou -o UserKnownHostsFile=./lidu_vbot.hosts -o StrictHostKeyChecking=yes -o UpdateHostKeys=no -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -o ClearAllForwardings=yes -S "$LIDU_SSH_SOCKET")
monitor=""
cleanup_race_console() {
  if [[ -n "$monitor" ]]; then kill -TERM "$monitor" 2>/dev/null || true; fi
  if [[ -S "$LIDU_SSH_SOCKET" ]]; then /usr/bin/ssh "${args[@]}" -O exit "$target" 2>/dev/null || true; fi
  rmdir "$linkdir" 2>/dev/null || true
}
trap cleanup_race_console EXIT
echo "连接大头，打开比赛启动台。请保持本窗口开启。"
/usr/bin/ssh "${args[@]}" -MNf "$target"
if ! curl --noproxy '*' --max-time 2 -fs http://127.0.0.1:8791/state >/dev/null; then
  /usr/bin/python3 -Bu mapping_monitor.py --no-open &
  monitor=$!
fi
/usr/bin/python3 -Bu race_console.py --open

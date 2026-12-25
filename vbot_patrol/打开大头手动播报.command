#!/bin/zsh
set -eu
cd "$(dirname "$0")"
url=http://127.0.0.1:8803/
if curl --noproxy '*' --max-time 2 -fs "$url" | grep -q '大头 · 手动播报'; then
  open "$url"
  exit 0
fi
linkdir="$(mktemp -d /tmp/lidu-voice.XXXXXXXX)"
export LIDU_SSH_SOCKET="$linkdir/ssh"
target="vbot@$(/usr/bin/python3 -B -c 'from vbot_link import IP; print(IP)')"
args=(-o HostKeyAlias=lidu-datou -o UserKnownHostsFile=./lidu_vbot.hosts -o StrictHostKeyChecking=yes -o UpdateHostKeys=no -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -o ClearAllForwardings=yes -S "$LIDU_SSH_SOCKET")
cleanup_voice_console() {
  if [[ -S "$LIDU_SSH_SOCKET" ]]; then /usr/bin/ssh "${args[@]}" -O exit "$target" 2>/dev/null || true; fi
  rmdir "$linkdir" 2>/dev/null || true
}
trap cleanup_voice_console EXIT
echo "正在连接大头，请保持本窗口开启。按 Control+C 关闭播报台。"
/usr/bin/ssh "${args[@]}" -MNf "$target"
/usr/bin/python3 -Bu manual_voice.py --open

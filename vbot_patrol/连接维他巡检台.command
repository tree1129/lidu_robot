#!/bin/bash
set -eu
cd "$(dirname "$0")"
host="vbot@$(cat 大头地址.txt)"
ssh_opts=(-o HostKeyAlias=lidu-datou -o UserKnownHostsFile=./lidu_vbot.hosts -o StrictHostKeyChecking=yes -o UpdateHostKeys=no)
sock=$(mktemp -d /tmp/lidu.XXXXXX)/link
cleanup(){
 ssh "${ssh_opts[@]}" -S "$sock" -O exit "$host" 2>/dev/null || true
 if [[ -n "${syncpid:-}" ]];then kill "$syncpid" 2>/dev/null || true;fi
 rmdir "$(dirname "$sock")" 2>/dev/null || true
}
trap cleanup EXIT
echo '1 静态预览（60 秒）   2 机载项目终端（比赛、采点或建图）   3 原地语音测试（播一条模拟签到）   4 机载轨迹启动和回放'
read -r choice
if [[ "$choice" == 4 ]]; then rmdir "$(dirname "$sock")"; trap - EXIT; exec ./机载轨迹启动.command; fi
[[ "$choice" == 1 || "$choice" == 2 || "$choice" == 3 ]] || exit 1
if [[ "$choice" == 3 ]]; then
  ssh "${ssh_opts[@]}" -o ConnectTimeout=6 "$host" 'cd ~/lidu_vbot && timeout 25 bash run.sh speak-test'
  exit
fi
ssh "${ssh_opts[@]}" -M -S "$sock" -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -fNT -L 127.0.0.1:8789:127.0.0.1:8788 "$host"
if [[ "$choice" == 1 ]];then
  (for n in {1..25}; do if curl --noproxy "*" -fsS --max-time 1 http://127.0.0.1:8789/status.json >/dev/null 2>&1; then open http://127.0.0.1:8789/;break;fi;sleep 1;done) &
  ssh "${ssh_opts[@]}" -S "$sock" -t "$host" 'cd ~/lidu_vbot && bash run.sh preview'
else
  echo '运行时浏览器打开 http://127.0.0.1:8789/ ，请保留终端。'
  /usr/bin/python3 -Bu dashboard.py mirror &
  syncpid=$!
  ssh "${ssh_opts[@]}" -S "$sock" -t "$host" 'cd ~/lidu_vbot && exec bash --norc -i'
fi

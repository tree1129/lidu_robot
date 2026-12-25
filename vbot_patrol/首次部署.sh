#!/bin/bash
# For a new device only. Existing ~/lidu_vbot is never overwritten.
set -euo pipefail
cd "$(dirname "$0")"
export COPYFILE_DISABLE=1
[[ -s 大头地址.txt && -s lidu_vbot.hosts ]] || { echo '请先配置设备地址并核对 SSH 主机公钥。' >&2; exit 1; }
[[ "$(cat 大头地址.txt)" != "192.0.2.1" ]] || { echo '示例地址不能用于部署。' >&2; exit 1; }
shasum -a 256 -c SHA256SUMS
host="vbot@$(cat 大头地址.txt)"
ssh_opts=(-o HostKeyAlias=lidu-datou -o UserKnownHostsFile=./lidu_vbot.hosts -o StrictHostKeyChecking=yes -o UpdateHostKeys=no)
tar --no-xattrs -cf - app.py announcements.py voice_test.py readiness.py probe.py sensors.py vision.py patrol.py field.py template.html navigation.py actuator.py route.py run.sh dashboard.py dashboard.html guard_test.py models/labels.npy models/vision_model_quantized.onnx arm64/*.whl SHA256SUMS | ssh "${ssh_opts[@]}" -o ConnectTimeout=8 "$host" 'set -e; umask 077; mkdir "$HOME/lidu_vbot"; cd "$HOME/lidu_vbot"; tar -xf -; sha256sum -c SHA256SUMS; python3 -m zipfile -e arm64/*.whl lib; timeout 40 bash run.sh check'

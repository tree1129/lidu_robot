#!/bin/zsh
set -eu
cd "$(dirname "$0")"
python_path="$HOME/Library/Caches/lido-as2-py39/bin/python"
export PYTHONPATH="$HOME/Library/Caches/lido-lidar-v2"
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1
args=()
url=http://127.0.0.1:8794/
if [[ -f surveys/Lidu_V2_20261225_0911_4b7412_alignment/preferred_start.json ]]; then
  snapshot=$("$python_path" -B -c 'import json,hashlib,trial_start as t
b=t.PREFERENCE.read_bytes()
if hashlib.sha256(b).hexdigest()!=t.PREFERENCE_SHA256: raise SystemExit("请核实 V2 默认起点记录")
print(json.loads(b)["snapshot"])')
  args=(--snapshot "$snapshot")
  url=http://127.0.0.1:8796/
fi
if curl --noproxy '*' -fs --max-time 2 "$url" | grep -q '起跑线配准 · 丽都巡检'; then
  echo "本机起点配准服务已启动。请打开 $url"
  exit 0
fi
if ! "$python_path" -B -c 'import numpy,PIL,scipy' 2>/dev/null; then
  echo "请用项目 Python 环境安装 NumPy、Pillow、SciPy，或打开已保存的 review.html。"
  exit 1
fi
exec "$python_path" -Bu line_review.py "${args[@]}"

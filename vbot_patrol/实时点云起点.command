#!/bin/zsh
set -eu
cd "$(dirname "$0")"
url=http://127.0.0.1:8797/
export PYTHONPATH="$HOME/Library/Caches/lido-lidar-v2"
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
if curl --noproxy '*' -fs --max-time 2 "$url" | grep -q 'X-Cloud-Token'; then
  echo "实时点云已打开 $url"
  open "$url"
  exit 0
fi
echo "真机只读点云 $url"
exec "$HOME/Library/Caches/lido-as2-py39/bin/python" -Bu cloud_start.py --open

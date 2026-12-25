#!/bin/bash
set -e
cd "$(dirname "$0")"
envdir="$HOME/Library/Caches/lidu-vbot-py39"
if [[ ! -x "$envdir/bin/python" ]];then /usr/bin/python3 -m venv "$envdir";fi
py="$envdir/bin/python"
if ! "$py" -B -c 'import numpy, yaml, onnxruntime, tokenizers, PIL, scipy' 2>/dev/null;then
  "$py" -m pip install -r requirements.txt
fi
exec "$py" -B "$@"

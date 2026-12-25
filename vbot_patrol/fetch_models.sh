#!/bin/bash
# Fetch the exact CLIP revision used by the field demo. Existing files are verified.
set -euo pipefail
cd "$(dirname "$0")"
base=https://huggingface.co/Xenova/clip-vit-base-patch32/resolve/6b7c523703ae26e39be4b03774966f8571c7f523
verify() {
  if command -v shasum >/dev/null; then shasum -a 256 -c -
  else sha256sum -c -; fi
}
tmp=$(mktemp -d models/.download.XXXXXXXX)
trap 'rm -rf -- "$tmp"' EXIT
for path in tokenizer.json onnx/vision_model_quantized.onnx onnx/text_model_quantized.onnx; do
  target="models/${path##*/}"
  if [[ ! -e "$target" ]]; then
    hash=$(awk -v file="$target" '$2 == file {print $1}' models/SHA256SUMS)
    test "${#hash}" = 64
    curl --proto '=https' --proto-redir '=https' --retry 2 --connect-timeout 15 --max-time 600 -fsSL "$base/$path" -o "$tmp/artifact"
    printf '%s  %s\n' "$hash" "$tmp/artifact" | verify
    mv -n "$tmp/artifact" "$target"
  fi
done
verify < models/SHA256SUMS

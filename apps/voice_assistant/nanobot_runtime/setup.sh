#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
python=${PYTHON:-python3}
"$python" -c 'import platform,sys; assert (platform.machine(), sys.version_info[:2]) == ("riscv64", (3,12)), "Requires riscv64 and Python 3.12"'
"$python" -m venv --without-pip --system-site-packages .venv
"$python" -m pip --python "$PWD/.venv/bin/python" install --only-binary=:all: \
    --find-links "$PWD/wheels" -r requirements.lock
# Bianbu's ONNX Runtime declares NumPy >=2.2, but the bundled NumPy 1.26
# runs this Silero model. Verify it below instead of treating metadata alone as success.
if ! report=$("$python" -m pip --python "$PWD/.venv/bin/python" check 2>&1); then
    printf '%s\n' "$report" >&2
    if ! printf '%s\n' "$report" | grep -Fxq 'onnxruntime 1.24.0+spacemit.a3 has requirement numpy>=2.2.0, but you have numpy 1.26.4.' ||
       printf '%s\n' "$report" | grep -Fxv 'onnxruntime 1.24.0+spacemit.a3 has requirement numpy>=2.2.0, but you have numpy 1.26.4.' | grep -q .; then
        exit 1
    fi
fi
cd ..
nanobot_runtime/.venv/bin/python - <<'PY'
from main import VoiceNanobot
from vad.vad import DEFAULT_MODEL, Silero, SpeechWindow
assert not SpeechWindow(Silero(DEFAULT_MODEL)).finished(bytes(1280))
print("nanobot 导入及 Silero VAD 测试通过。")
PY
ollama show k1-qwen25-05b-local:latest >/dev/null

#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_ROOT="$(dirname "$SCRIPT_DIR")"
ENV_FILE="$PACKAGE_ROOT/.env"

# Load env & other variables
echo "INFO: Setting environment variables"
if [[ ! -f "$ENV_FILE" ]]; then
    echo "ERROR: Missing environment file: $ENV_FILE" >&2
    exit 1
fi

set -a
source "$ENV_FILE"
set +a


echo "INFO: Starting the $QWEN_MODEL server"
vllm serve $QWEN_MODEL \
  --host $QWEN_HOST \
  --port $QWEN_PORT \
  --api-key "$QWEN_API_KEY" \
  --max-model-len 4096 \
  --gpu-memory-utilization 0.9 \
  --limit-mm-per-prompt '{"image":1,"video":0}' \
  --api-server-count 10 \
  --disable-log-stats \
#   --reasoning-parser qwen3 \
#   --headless \

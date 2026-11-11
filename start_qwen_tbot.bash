#!/usr/bin/env bash
set -euo pipefail

# Use the same key in the server terminal and the ROS client terminal.
: "${QWEN_API_KEY:?Set QWEN_API_KEY before starting the server}"
export VLLM_USE_FLASHINFER_SAMPLER="${VLLM_USE_FLASHINFER_SAMPLER:-0}"
exec vllm serve "${QWEN_MODEL:-Qwen/Qwen2.5-VL-3B-Instruct-AWQ}" \
  --host "${QWEN_HOST:-127.0.0.1}" \
  --port "${QWEN_PORT:-8000}" \
  --api-key "$QWEN_API_KEY" \
  --max-model-len 8192 \
  --gpu-memory-utilization "${QWEN_GPU_MEMORY_UTILIZATION:-0.85}" \
  --limit-mm-per-prompt '{"image":1,"video":0}'

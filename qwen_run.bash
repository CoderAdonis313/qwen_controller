export VLLM_USE_FLASHINFER_SAMPLER=0
export QWEN_API_KEY="abhinav"

vllm serve Qwen/Qwen2.5-VL-3B-Instruct-AWQ \
  --host 0.0.0.0 \
  --port 8000 \
  --api-key "$QWEN_API_KEY" \
  --max-model-len 8192 \
  --gpu-memory-utilization 0.85 \
  --limit-mm-per-prompt '{"image":1,"video":0}'
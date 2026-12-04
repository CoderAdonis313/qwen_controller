cd ~/dev/ros2_codes/research_ws/src/qwen_controller
BAG_NAME="mpose_run_$(date +%s)"

echo "INFO: Saving to rosbag $BAG_NAME"
ros2 bag record \
  --storage sqlite3 \
  --output "rosbags/$BAG_NAME" \
  --all
#!/usr/bin/bash
cd ~/Dev/ros2_codes/research_ws

source /opt/ros/jazzy/setup.bash
source install/setup.bash

echo "INFO: Importing env variables"
set -a
source src/qwen_controller/.env
set +a

echo "INFO: Running the node here"
ros2 run qwen_controller qwen_client_node

# Please run demo.launch.py in a separate file !!!!
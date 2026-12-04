#!/usr/bin/bash
cd ~/dev/ros2_codes/research_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

echo "INFO: Importing env variables"
set -a
source src/qwen_controller/.env
set +a

# Bluetooth earphones only expose a mic in the headset (HFP/HSP) profile.
card=$(pactl list short cards | awk '/bluez_card/ {print $2; exit}')
if [ -n "$card" ]; then
    echo "INFO: Switching $card to headset profile"
    pactl set-card-profile "$card" handsfree_head_unit 2>/dev/null ||
        pactl set-card-profile "$card" headset_head_unit
else
    echo "WARN: No Bluetooth card found, the default mic will be used"
fi

echo "INFO: Running the voice client node"
ros2 run qwen_controller qwen_voice_client_node "$@"

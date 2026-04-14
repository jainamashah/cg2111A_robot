#!/bin/bash
# Run pi_sensor.py without flashing Arduino

export PATH=/home/jainam/.local/bin:$PATH

PORT="$(arduino-cli board list 2>/dev/null | grep "arduino:avr:mega" | awk '{print $1}' | head -n1)"
[ -z "$PORT" ] && PORT="$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -n1)"
[ -z "$PORT" ] && PORT="/dev/ttyACM0"

echo "Using port: $PORT"
source "$(dirname "$0")/env/bin/activate"
ROBOT_PORT="$PORT" python3 "$(dirname "$0")/pi_sensor.py"

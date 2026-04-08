#!/bin/bash
# Script to compile and upload Arduino code, then run pi_sensor.py

export PATH=/home/jainam/.local/bin:$PATH

SKETCH_DIR="$(dirname "$0")/arduino/Alex"
PY_SCRIPT="$(dirname "$0")/pi_sensor.py"
FQBN="arduino:avr:mega"

PORT="$(arduino-cli board list | grep "arduino:avr:mega" | awk "{print \$1}" | head -n 1)"
if [ -z "$PORT" ]; then
  PORT="$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -n 1)"
fi
if [ -z "$PORT" ]; then
  echo "No serial upload port found"
  exit 1
fi

echo "Using upload port: $PORT"

echo "Compiling Alex..."
arduino-cli compile --fqbn "$FQBN" --libraries /home/jainam/Arduino/libraries "$SKETCH_DIR" || { echo "Alex compile failed"; exit 1; }
arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$SKETCH_DIR" || { echo "Alex upload failed"; exit 1; }

echo "Arduino code uploaded successfully. Waiting for serial to stabilize..."
sleep 3
echo "Starting pi_sensor.py..."

source "$(dirname "$0")/env/bin/activate"
ROBOT_PORT="$PORT" python3 "$PY_SCRIPT"

#!/bin/bash
BIN=/home/mampaudio/Documents/ULLLAS/build/ulllas

echo "Starting ULLLAS receiver (port 9000)..."
konsole -e bash -c "$BIN recv --jitter 2 --buffer 256 --drift-comp; read -p 'Press Enter to close...'" &

echo "Starting ULLLAS sender (port 9001)..."
konsole -e bash -c "$BIN send --buffer 256 --port 9001; read -p 'Press Enter to close...'" &

echo "Both windows launched."

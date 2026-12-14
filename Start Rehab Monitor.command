#!/bin/bash
cd "$(dirname "$0")" || exit 1
echo "Starting IM948 Rehab Monitor..."
if ! python3 app.py; then
    echo "The monitor stopped with an error. Take a screenshot of this window."
    read -r -p "Press Enter to close this window."
fi

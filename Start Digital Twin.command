#!/bin/bash
# Double-click this file in Finder to start the elbow digital twin
# (Milestone 6, two sensors: A = upper arm, B = forearm).
# Closing the app window ends the program.

cd "$(dirname "$0")" || exit 1        # run from the folder this file is in

echo "Starting the IM948 elbow digital twin..."
if ! python3 twin_app.py; then
    echo ""
    echo "The digital twin stopped with an error (see the messages above)."
    echo "Take a screenshot of this window to get help."
    read -r -p "Press Enter to close this window."
fi

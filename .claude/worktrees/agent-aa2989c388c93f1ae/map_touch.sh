#!/bin/bash
sleep 20
export DISPLAY=:0
export XAUTHORITY=/home/wcs/.Xauthority

# Extract the ID using grep and sed
TOUCH_ID=$(xinput list | grep -i "ILITEK" | grep -Po 'id=\K\d+' | head -n 1)

if [ -n "$TOUCH_ID" ]; then
    xinput map-to-output "$TOUCH_ID" HDMI-3
    echo "Successfully mapped ID: $TOUCH_ID to HDMI-3"
else
    echo "Search failed. Current xinput list is:"
    xinput list
fi

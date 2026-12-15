#!/data/data/com.termux/files/usr/bin/sh
set -eu

if [ -z "$LIDAR_USB_PYTHON" ]; then
    echo "Termux USB launcher did not receive the Python executable" >&2
    exit 1
fi
exec "$LIDAR_USB_PYTHON" -m vehicle_lidar.usb_bridge --usb-callback

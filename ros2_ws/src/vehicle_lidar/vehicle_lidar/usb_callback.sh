#!/data/data/com.termux/files/usr/bin/sh
set -eu
: "${TERMUX_USB_FD:?Missing Android USB descriptor}"
: "${LIDAR_USB_PACKAGE_ROOT:?Missing USB bridge package root}"
export PYTHONPATH="${LIDAR_USB_PACKAGE_ROOT}${PYTHONPATH:+:$PYTHONPATH}"
exec "${LIDAR_USB_PYTHON:?Missing Termux Python}" -m vehicle_lidar.usb_bridge --usb-callback

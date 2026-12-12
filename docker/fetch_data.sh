#!/bin/bash
# Download the demo bag into <data>: the LI-Init Livox Avia indoor bag (hku-mars Google Drive folder
# 1PVbJ7Tj5FOFE0pkVJ_k3_ata-5j9UwR3), ~170-210 MB, /livox/lidar livox_ros_driver/CustomMsg at 10 Hz.
# The IMU topic in it is not used by Onion-LO++ (LiDAR only). Needs: pip install gdown.
#   fetch_data.sh <data>
set -eu
OUT=${1:?data dir}; mkdir -p "$OUT"; cd "$OUT"
[ -s avia_500ms_indoor.bag ] || gdown --no-cookies 1ZeuSIpWd86Q8NVRIMAVxI6zdKaWPDgUS -O avia_500ms_indoor.bag
ls -la

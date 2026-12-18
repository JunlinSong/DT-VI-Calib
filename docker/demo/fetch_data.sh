#!/usr/bin/env bash
# Download the TUM-VI IMU-camera calibration bag used by the README (1.0 GB).
# Usage: docker/demo/fetch_data.sh <data_dir>
set -euo pipefail
DIR="${1:?usage: fetch_data.sh <data_dir>}"
BASE=https://cdn2.vision.in.tum.de/tumvi/calibrated/512_16
NAME=dataset-calib-imu1_512_16.bag
mkdir -p "${DIR}"
cd "${DIR}"
[ -f "${NAME}" ] || curl -fL -o "${NAME}" "${BASE}/${NAME}"
curl -fsSL -o "${NAME}.md5" "${BASE}/${NAME}.md5"
echo "$(cut -d' ' -f1 "${NAME}.md5")  ${NAME}" | md5sum -c -

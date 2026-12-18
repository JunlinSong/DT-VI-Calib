#!/usr/bin/env bash
# Headless DT-VI-Calib demo: camera calibration, then IMU-camera spatial-temporal
# calibration on the TUM-VI calib-imu1 sequence; checks the result with check_result.py.
set -uo pipefail
BAG="${DEMO_BAG:-/data/dataset-calib-imu1_512_16.bag}"
SKIP="${DEMO_SKIP_IMAGES:-1}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
SRC="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
GRID="${SRC}/data/aprilgrid_6x6.json"

if [ ! -f "${BAG}" ]; then
    echo "[demo] bag not found: ${BAG} (see docker/demo/fetch_data.sh)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi
mkdir -p "${OUT}"
echo "[demo] bag=${BAG} skip_images=${SKIP} out=${OUT}"

echo "[demo] step 1/2: basalt_calibrate (stereo, ds ds)"
t0=$(date +%s)
basalt_calibrate --dataset-path "${BAG}" --dataset-type bag --aprilgrid "${GRID}" \
    --result-path "${OUT}/" --cam-types ds ds > "${OUT}/calib_cam.log" 2>&1
rc1=$?
t1=$(date +%s)
grep -E "Optimization Converged|Saved calibration|mean reprojection" "${OUT}/calib_cam.log" | tail -3
echo "[demo] basalt_calibrate exit=${rc1} wall=$((t1 - t0)) s"

echo "[demo] step 2/2: basalt_calibrate_imu (IMU timestamps shifted by td_set = 50 ms)"
basalt_calibrate_imu --dataset-path "${BAG}" --dataset-type bag --aprilgrid "${GRID}" \
    --result-path "${OUT}/" --gyro-noise-std 0.000282 --accel-noise-std 0.016 \
    --skip-images "${SKIP}" > "${OUT}/calib_imu.log" 2>&1
rc2=$?
t2=$(date +%s)
echo "[demo] basalt_calibrate_imu exit=${rc2} wall=$((t2 - t1)) s"

python3 -I "${SRC}/docker/demo/check_result.py" "${OUT}/calib_imu.log" \
    "${SRC}/data/tumvi_512_ds_calib.json" "${rc1}" "${rc2}"

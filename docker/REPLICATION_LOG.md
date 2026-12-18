---
venue: ICRA
year: 2026
repo: JunlinSong__DT-VI-Calib
url: https://github.com/JunlinSong/DT-VI-Calib
commit: 74c2a6e
paper: "Unleashing the Power of Discrete-Time State Representation: Ultrafast Target-based IMU-Camera Spatial-Temporal Calibration"
languages: C++ (Basalt fork), Python helpers
ros: none (rosbag reader vendored)
upstream_docker: "Dockerfile broken (docker/b_image_focal: Intel RealSense apt repo librealsense.intel.com no longer resolves; toolchain-only image that does not build the code anyway)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/check_result.py, docker/demo/fetch_data.sh
base_image: ubuntu:20.04
gpu_required: "no"
data: "downloaded: TUM-VI dataset-calib-imu1_512_16.bag (1.0 GB, md5 checked), the sequence used in the README"
demo: "basalt_calibrate (stereo double-sphere) then basalt_calibrate_imu (paper's discrete-time IMU-camera calibration, IMU timestamps shifted by 50 ms) on TUM-VI calib-imu1 at 20/10/5 Hz; time offset and T_i_c checked against the injected offset and Basalt's TUM-VI reference calibration"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/junlinsong__dt-vi-calib:demo . && docker/demo/fetch_data.sh <data> && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/junlinsong__dt-vi-calib:demo"
result: success
result_detail: "TUM-VI calib-imu1, IMU shifted +50 ms: estimated offset 50.165/50.163/50.164 ms at 20/10/5 Hz (error 0.165/0.163/0.164 ms; paper Table IV Ours (Midpoint) 0.165/0.164/0.165 ms); mean reprojection 0.0869/0.0874/0.0882 px (paper 0.087/0.088/0.088); optimization 215/122/60 ms on 3 CPUs (paper 196/94/50 ms); T_i_c within 2.6 mm / 0.07 deg of Basalt's shipped TUM-VI calibration; converged in 5 iterations; [demo] RESULT: PASS"
fixes: "upstream b_image_focal unusable (RealSense apt repo DNS failure), own Dockerfile.demo with plain Ubuntu 20.04 apt deps (no RealSense/clang/LLVM repo); CXX_MARCH=x86-64 instead of native for a portable image; only basalt_calibrate and basalt_calibrate_imu built (-j3)"
image_size: 1.68 GB
build_minutes: 17
work_minutes: 65
date: "2026-12-16"
---

## Summary

Success. DT-VI-Calib is a Basalt fork. It replaces the B-spline trajectory of Basalt's IMU-camera
calibration with discrete-time per-frame states joined by midpoint IMU preintegration, and it
estimates gravity jointly. Both executables run headless: the Pangolin GUI is disabled in `main`.

I ran the README pipeline in Docker on the README's TUM-VI sequence (`dataset-calib-imu1_512_16.bag`):

1. `basalt_calibrate` for stereo double-sphere intrinsics and extrinsics.
2. `basalt_calibrate_imu` for the paper's method. The code shifts the IMU timestamps by
   `td_set = {50}` ms.

The method recovered 50.165 ms, which is a 0.165 ms error. The paper's Table IV (TUM-VI, Ours
(Midpoint)) gives a time-offset RMSE of 0.165 / 0.164 / 0.165 ms at 20 / 10 / 5 Hz. I measured
0.165 / 0.163 / 0.164 ms. The reprojection error (0.087–0.088 px) and the optimization times
(215 / 122 / 60 ms against the paper's 196 / 94 / 50 ms) also match. The camera-IMU extrinsics are
within 2.6 mm and 0.07° of Basalt's TUM-VI calibration shipped in `data/`.

## Repository

- Basalt code base with all third-party code vendored in `thirdparty/` (Pangolin, opengv, apriltag,
  ROS bag reader, basalt-headers with Eigen 3.4 / Sophus / cereal, CLI11). There are no submodules.
- `src/calibrate.cpp` (camera calibration) and `src/calibrate_imu.cpp` (IMU-camera calibration) were
  changed to run headless. `calibrate_imu.cpp` loops over `td_set` (ms), the offset added to the IMU
  timestamps when the bag is loaded (`dataset_io_rosbag.h`).
- The method is in `include/basalt/optimization/spline_optimize.h` (despite its name, it holds the
  discrete-time states and `IntegratedImuMeasurement` factors) and `src/calibration/cam_imu_calib.cpp`.
- `docker/b_image_bionic` and `docker/b_image_focal` are Basalt's CI toolchain images. They do not
  build the project.

## Steps

1. Read the README, the CMake files and the two entry points. Both calibrators are already headless
   (`show_gui=false`). `basalt_calibrate_imu` prints `T_i_c<i>`, `cam_time_offset` for each
   iteration and `total opt_time`, but it does not save a calibration file.
2. Tried the upstream `docker/b_image_focal/Dockerfile`. It failed at apt:
   `Failed to fetch https://librealsense.intel.com/... No address associated with hostname` and then
   `E: Unable to locate package librealsense2-dev`. This image only provides a toolchain, and
   calibration needs neither RealSense nor clang, so I left it untouched.
3. Wrote `docker/Dockerfile.demo`:
   - Base `ubuntu:20.04`, the README's apt list (`install_ubuntu_deps.sh`) plus GL headers for
     Pangolin.
   - `cmake -DCXX_MARCH=x86-64`, because the default `native` would tie the image to the build host.
   - `cmake --build build --target basalt_calibrate basalt_calibrate_imu -- -j3`, with the binaries
     installed to `/usr/local/bin`.
   - Non-root user `calib`.

   The build compiled cleanly on the first try. Most of the 17 minutes went to slow apt downloads
   (485 packages); compilation took about 5 minutes.
4. Downloaded the bag (1.09 GB). Its MD5 matches the server's `.md5`.
5. Wrote `docker/demo/run_demo.sh`. It runs both tools into a `mktemp -d` directory (or `DEMO_OUT`)
   and then calls `docker/demo/check_result.py`, which parses the log. The checks are:
   - Both tools exit with code 0.
   - The optimization converged.
   - The final `cam_time_offset` is within 5 ms of +50 ms.
   - Each `T_i_c` is within 1 cm and 1° of `data/tumvi_512_ds_calib.json`.

   My first checker compared only the magnitude of the offset. After reading `dataset_io_rosbag.h`
   (the IMU time is shifted by `+td`, and the optimizer adds the offset to the camera time), I made
   it check the sign as well.
6. Ran the demo with `--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, as the non-root user, at
   `DEMO_SKIP_IMAGES=1, 2, 4` (20 / 10 / 5 Hz). All three runs passed.
7. All containers ran with `--cpus=3` and every build used at most 3 parallel jobs (`-j3`). I
   removed the two superseded untagged images from my earlier builds.

## Result

20 Hz (default `docker run`):

```
[demo] bag=/data/dataset-calib-imu1_512_16.bag skip_images=1 out=/tmp/tmp.8iHfkD0h7P
[demo] step 1/2: basalt_calibrate (stereo, ds ds)
[demo] basalt_calibrate exit=0 wall=23 s
[demo] step 2/2: basalt_calibrate_imu (IMU timestamps shifted by td_set = 50 ms)
[demo] basalt_calibrate_imu exit=0 wall=23 s
[demo] exit codes: basalt_calibrate=0 basalt_calibrate_imu=0
[demo] converged=True iterations=5 total_opt_time_ms=215.0 mean_reprojection=0.0869407
[demo] estimated cam_time_offset=50.165 ms (injected 50 ms, |error|=0.165 ms)
[demo] T_i_c0: t=[0.0459 -0.0696 -0.0450] m; vs reference: dt=2.31 mm, dR=0.063 deg
[demo] T_i_c1: t=[-0.0551 -0.0680 -0.0475] m; vs reference: dt=2.53 mm, dR=0.037 deg
[demo] RESULT: PASS
```

Comparison with the paper's Table IV (TUM-VI, Ours (Midpoint)):

| Image rate | Time-offset error, ours | Time-offset error, paper | Reprojection error (px), ours | Reprojection error (px), paper | Optimization time, ours | Optimization time, paper |
|---|---|---|---|---|---|---|
| 20 Hz | 0.165 ms | 0.165 ms | 0.0869 | 0.087 | 215 ms | 196 ± 20 ms |
| 10 Hz | 0.163 ms | 0.164 ms | 0.0874 | 0.088 | 122 ms | 94 ± 11 ms |
| 5 Hz | 0.164 ms | 0.165 ms | 0.0882 | 0.088 | 60 ms | 50 ± 5 ms |

The camera intrinsics step (`basalt_calibrate`) converged with a mean reprojection error of
0.0854 px. The whole demo takes about 50 s of wall time, mostly spent reading the bag and detecting
corners.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JunlinSong__DT-VI-Calib.git
cd JunlinSong__DT-VI-Calib
docker build -f docker/Dockerfile.demo -t osrr/junlinsong__dt-vi-calib:demo .
docker/demo/fetch_data.sh <data>          # 1.0 GB TUM-VI bag, md5-checked
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/junlinsong__dt-vi-calib:demo
# 10 Hz / 5 Hz: add -e DEMO_SKIP_IMAGES=2 or 4; keep the logs with -e DEMO_OUT=/out -v <out>:/out
```

## Limitations / notes

- I ran a single offset (+50 ms, the code's default `td_set`). The paper sweeps -50…+50 ms in 10 ms
  steps and reports the RMSE. The other offsets can be run by editing `td_set` in
  `src/calibrate_imu.cpp`.
- The spatial reference I used is Basalt's TUM-VI calibration shipped in
  `data/tumvi_512_ds_calib.json`, not the Kalibr reference used by the paper, which is not in the
  repository. Agreement is 2.3–2.6 mm and below 0.07°. I did not reproduce the paper's
  sub-millimetre translation RMSE against Kalibr.
- I did not reproduce the paper's Euler-integration variant, the Kalibr and Basalt baselines, the
  EuRoC experiments or the Open-VINS ATE tables. Only the shipped midpoint method is wired in.
- The optimization times are 10–30 % above the paper's because the container is limited to 3 CPUs
  and the build uses `-march=x86-64` instead of `native`.
- CPU only; no GPU is needed. The upstream `docker/b_image_*` were left untouched.
- The final rebuild was run before a comment-only reflow of the `Dockerfile.demo` header. Its
  instructions are unchanged.

## Reviewer note (2026-12-16)

Kept as success. The core method ran on the real TUM-VI calib-imu1 data, and the time-offset error, reprojection error and timing were compared with the paper's Table IV (Ours, Midpoint). The error matches to within 0.001 ms. Not covered: the -50 to +50 ms sweep and its RMSE, the Kalibr-referenced extrinsic RMSE, the baselines, EuRoC and the Open-VINS tables. The upstream `b_image_focal` Dockerfile fails because the RealSense apt repository no longer resolves; it was left untouched, and a separate `docker/Dockerfile.demo` was added.

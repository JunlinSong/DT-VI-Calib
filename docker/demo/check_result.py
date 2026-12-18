"""Parse the basalt_calibrate_imu log and compare with a reference calibration.

Usage: check_result.py <calib_imu.log> <reference_calib.json> <rc_cam> <rc_imu>
Prints the estimated camera time offset and T_i_c per camera, their errors with
respect to the reference (Basalt's TUM-VI 512 calibration shipped in data/) and
"[demo] RESULT: PASS|FAIL".
"""
import json
import math
import re
import sys

INJECTED_OFFSET_S = 0.050   # td_set{50} in src/calibrate_imu.cpp
TOL_OFFSET_S = 0.005
TOL_TRANS_M = 0.01
TOL_ROT_DEG = 1.0
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def quat_to_rot(qx, qy, qz, qw):
    return [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ]


def rot_angle_deg(r_a, r_b):
    trace = sum(r_a[k][i] * r_b[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def parse_log(path):
    with open(path, encoding="utf-8", errors="replace") as handle:
        lines = [ANSI.sub("", line).rstrip("\n") for line in handle]
    offsets, poses, info = [], {}, {}
    for i, line in enumerate(lines):
        match = re.search(r"cam_time_offset (-?[0-9.]+) s", line)
        if match:
            offsets.append(float(match.group(1)))
        match = re.match(r"T_i_c(\d+):$", line.strip())
        if match:
            rows = [[float(v) for v in lines[i + k].split()] for k in range(1, 4)]
            poses[int(match.group(1))] = rows
        match = re.search(r"mean reprojection ([0-9.eE+-]+)", line)
        if match:
            info["mean_reproj"] = float(match.group(1))
        match = re.search(r"total opt_time ([0-9.]+) ms", line)
        if match:
            info["total_ms"] = float(match.group(1))
        if "Optimization Converged" in line:
            info["converged"] = True
    info["iterations"] = len(offsets)
    return offsets, poses, info


def main():
    log_path, ref_path, rc_cam, rc_imu = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    offsets, poses, info = parse_log(log_path)
    with open(ref_path, encoding="utf-8") as handle:
        ref = json.load(handle)["value0"]["T_imu_cam"]

    ok = rc_cam == 0 and rc_imu == 0 and info.get("converged", False) and offsets and poses
    print(f"[demo] exit codes: basalt_calibrate={rc_cam} basalt_calibrate_imu={rc_imu}")
    print(f"[demo] converged={info.get('converged', False)} iterations={info['iterations']} "
          f"total_opt_time_ms={info.get('total_ms')} mean_reprojection={info.get('mean_reproj')}")
    if offsets:
        # The IMU timestamps are shifted by +50 ms when loading (dataset_io_rosbag.h), and the
        # optimizer adds its estimate to the camera timestamps, so it must converge to +50 ms.
        err = abs(offsets[-1] - INJECTED_OFFSET_S)
        print(f"[demo] estimated cam_time_offset={offsets[-1] * 1e3:.3f} ms "
              f"(injected {INJECTED_OFFSET_S * 1e3:.0f} ms, |error|={err * 1e3:.3f} ms)")
        ok = ok and err < TOL_OFFSET_S
    for cam, rows in sorted(poses.items()):
        ref_pose = ref[cam]
        r_ref = quat_to_rot(ref_pose["qx"], ref_pose["qy"], ref_pose["qz"], ref_pose["qw"])
        t_est = [rows[k][3] for k in range(3)]
        t_ref = [ref_pose["px"], ref_pose["py"], ref_pose["pz"]]
        d_t = math.sqrt(sum((a - b) ** 2 for a, b in zip(t_est, t_ref)))
        d_r = rot_angle_deg([row[:3] for row in rows], r_ref)
        print(f"[demo] T_i_c{cam}: t=[{t_est[0]:.4f} {t_est[1]:.4f} {t_est[2]:.4f}] m; "
              f"vs reference: dt={d_t * 1e3:.2f} mm, dR={d_r:.3f} deg")
        ok = ok and d_t < TOL_TRANS_M and d_r < TOL_ROT_DEG
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

## DT-VI-Calib
Discrete-Time Visual-Inertial Calibration

## Description
This repo contains the code for Ultrafast Target-based IMU-Camera Spatial-Temporal Calibration. The algorithm is designed with Discrete-Time State Representation.

<details>
<summary><b>Reference</b></summary>
<br>

```
@inproceedings{song2026unleashing,
  title={Unleashing the Power of Discrete-Time State Representation: Ultrafast Target-based IMU-Camera Spatial-Temporal Calibration},
  author={Song, Junlin and Richard, Antoine and Olivares-Mendez, Miguel},
  booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)},
  pages={12755--12762},
  year={2026},
  organization={IEEE}
}

@phdthesis{song2025calibration,
  title={Calibration for Vision-based Multi-sensor System},
  author={Song, Junlin},
  year={2025},
  school={Space Robotics (SpaceR) Research Group, Interdisciplinary Centre for Security, Reliability and Trust (SnT), University of Luxembourg},
  note ={\url{https://hdl.handle.net/10993/67005}}
}
```

</details>

## Installation

<details>
<summary><b>Docker</b></summary>
<br>

```
git clone https://github.com/JunlinSong/DT-VI-Calib
cd DT-VI-Calib
docker build -f docker/Dockerfile.demo -t dt-vi-calib:demo .
docker/demo/fetch_data.sh ~/tumvi        # TUM-VI dataset-calib-imu1_512_16.bag (1.0 GB, md5-checked)
docker run --rm -v ~/tumvi:/data:ro dt-vi-calib:demo
```

The demo runs `basalt_calibrate` and `basalt_calibrate_imu` (IMU timestamps shifted by `td_set` = 50 ms), then checks the estimated time offset and `T_i_c`. No GPU is needed.

```
[demo] estimated cam_time_offset=50.165 ms (injected 50 ms, |error|=0.165 ms)
[demo] T_i_c0: t=[0.0459 -0.0696 -0.0450] m; vs reference: dt=2.31 mm, dR=0.063 deg
[demo] T_i_c1: t=[-0.0551 -0.0680 -0.0475] m; vs reference: dt=2.53 mm, dR=0.037 deg
[demo] RESULT: PASS
```

Options:
- `-e DEMO_SKIP_IMAGES=2` or `4` for 10 Hz or 5 Hz images (default `1`, 20 Hz).
- `-e DEMO_OUT=/out -v ~/calib_out:/out` keeps the logs and `calibration.json` (run `mkdir -p ~/calib_out` first).

The PASS check assumes the default `td_set{50}`. For other offsets, rebuild the image and read the results in `calib_imu.log`.

</details>

<details>
<summary><b>Build from source (tested on Ubuntu 20.04 and 24.04)</b></summary>
<br>

```
git clone https://github.com/JunlinSong/DT-VI-Calib
cd DT-VI-Calib
./scripts/install_deps.sh
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=Yes
make -j8
```

Then:

1, download a calibration file: dataset-calib-imu1_512_16.bag
```
https://cdn2.vision.in.tum.de/tumvi/calibrated/512_16/
```

2, calibrate stereo extrinsics and intrinsics
```
./basalt_calibrate --dataset-path ~/Downloads/dataset-calib-imu1_512_16.bag --dataset-type bag --aprilgrid ../data/aprilgrid_6x6.json --result-path ~/calib_result/ --cam-types ds ds
```

3, perform IMU-Camera Spatial-Temporal Calibration
```
./basalt_calibrate_imu --dataset-path ~/Downloads/dataset-calib-imu1_512_16.bag --dataset-type bag --aprilgrid ../data/aprilgrid_6x6.json --result-path ~/calib_result/ --gyro-noise-std 0.000282 --accel-noise-std 0.016 --skip-images 1
```

For --aprilgrid, one can find explanation from [kalibr](https://github.com/ethz-asl/kalibr/wiki/calibration-targets).  
For --skip-images, one can choose 1, 2, 4, referring to 20hz, 10hz, 5hz for image frequency, if the original image frequency is 20hz.  
To try different time offset (unit: ms), one can modify [td_set] in calibrate_imu.cpp.  
Suggestions on potential improvements of this repo can be found in Sec. 6.8 of ["**Calibration for Vision-based Multi-sensor System**."](https://hdl.handle.net/10993/67005)

</details>

## Acknowledgment
This repo is based on [basalt](https://gitlab.com/VladyslavUsenko/basalt).

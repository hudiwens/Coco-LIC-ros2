<h1 align="center">Coco-LIC for ROS 2</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros" alt="ROS 2 Jazzy"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-blue" alt="License: GPL-3.0"></a>
  <a href="https://github.com/hudiwens/Coco-LIC-ros2/actions/workflows/ci.yml"><img src="https://github.com/hudiwens/Coco-LIC-ros2/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

<p align="center"><b>English</b> | <a href="README_zh.md">简体中文</a></p>

[Coco-LIC](https://github.com/APRIL-ZJU/Coco-LIC) is a LiDAR–inertial–camera odometry with a non-uniform B-spline
trajectory (Lang et al., RA-L 2023). It was written for ROS 1. This repository builds it for **ROS 2 Jazzy on Ubuntu
24.04, without changing its sources**: the original repository is a submodule at a fixed commit, and a small interface layer
provides the classes of ROS 1 that it uses.

This is an unofficial port. The odometry is the work of the authors of Coco-LIC; please [cite](#citation) their paper.

- The estimates agree with those of the ROS 1 version, up to the scatter between runs of one version
  ([comparison](#comparison-with-ros-1)).
- Livox LiDARs (`CustomMsg`) and LiDARs with `PointCloud2` messages, raw and compressed images
- ROS 1 bags are converted without a ROS installation, including Livox messages
- The inputs of [Gaussian-LIC and Gaussian-LIC2](https://github.com/APRIL-ZJU/Gaussian-LIC) can be recorded without losing a
  message
- A configuration for the handheld sequences of the [MCD dataset](https://mcdviral.github.io/)

Like the original, it runs on recorded bags, not on live topics.

## Installation

```bash
git clone --recursive https://github.com/hudiwens/Coco-LIC-ros2.git && cd Coco-LIC-ros2
```

**With Docker.** No GPU is needed. The build runs 4 compiler jobs, which take about 10 GB of memory. With less, add
`--build-arg BUILD_JOBS=1`, which takes about 4 GB.

```bash
docker build -t coco-lic-ros2 .
docker run --rm -it -v /path/to/data:/data coco-lic-ros2
```

**Without Docker**, on Ubuntu 24.04 with ROS 2 Jazzy: install the packages listed in the [Dockerfile](Dockerfile), then
Ceres 2.0.0 with the commands given there. Coco-LIC does not compile with Ceres 2.2, the version of Ubuntu 24.04. Clone the
repository into `src/` of a workspace and build it there:

```bash
colcon build --packages-select coco_lic --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

**Compiler options.** With `-DCOCO_LIC_NATIVE=ON` (Docker: `--build-arg COCO_LIC_NATIVE=ON`), the program is compiled for the
processor of the machine, as the original usually is: PCL 1.13, which it asks for, passes these options on if it was built from
source. The rounding is then the same as that of the original. The default runs on every processor with SSE4.2.

## Usage

**1. Convert the bag** if it is a ROS 1 bag. The script needs only Python and `pip install rosbags`; in the container it is
`/opt/rosbags/bin/python /ws/src/coco-lic-ros2/scripts/convert_bags.py`.

```bash
python3 scripts/convert_bags.py --out /data/CBD_Building_01 /data/CBD_Building_01.bag
```

Several bags, for example one for each sensor, become one bag. `--topics`, `--start` and `--duration` select a part.
Coco-LIC counts its start time from the first message of the new bag, which can be later than that of the original ones; the
script prints the difference.

**2. Run Coco-LIC.**

```bash
ros2 launch coco_lic odometry.launch.py config:=fastlivo2 bag:=/data/CBD_Building_01 output:=/data/results
```

| Argument | Meaning |
|---|---|
| `config` | name of a configuration (see below), or the path of your own `config/ct_odometry_*.yaml` |
| `bag` | directory of the ROS 2 bag |
| `start`, `duration` | part of the bag in seconds; default: the values of the configuration |
| `output` | directory for the trajectory `<bag>_LICO.txt`: poses of the IMU with 100 Hz in the TUM format |
| `recording` | new ROS 2 bag for the inputs of Gaussian-LIC, if `if_3dgs` is true in the configuration |

| Configuration | Dataset | LiDAR | Tested with this port |
|---|---|---|---|
| `fastlivo2` | [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) | Livox Avia | yes |
| `mcd` | [MCD](https://mcdviral.github.io/), handheld rig (`tuhh_*`) | Ouster OS1-64 | yes |
| `fastlivo` | [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) | Livox Avia | no |
| `r3live` | [R3LIVE](https://github.com/ziv-lin/r3live_dataset) | Livox Avia | no |
| `viral` | [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) | Ouster, 16 beams | no |
| `lvisam` | [LVI-SAM](https://github.com/TixiaoShan/LVI-SAM) | Velodyne VLP-16 | no |
| `m2dgr` | [M2DGR](https://github.com/SJTU-ViSYS/M2DGR) | Velodyne, 32 beams | no |

All of them except `mcd` are the files of Coco-LIC. If you ran one of the untested ones, please tell us in an issue.

**Your own data.** Copy `config/` of Coco-LIC, adapt the topics, the calibration and the noise of the IMU, and pass the main
file with `config:=/path/to/config/ct_odometry_mine.yaml`. The directory has to be called `config`, because Coco-LIC looks
for the other files there. The rig should not move at the start, while the IMU is initialized.

**In RViz**, the topics with standard messages can be shown, for example `/spline/trajectory`, `/track_img` and
`/pose_for_gs`.

## Comparison with ROS 1

Coco-LIC is not deterministic: two runs on the same bag differ, also under ROS 1. We therefore ran both versions several times and
compared the differences between the versions with those between runs of one version. The values are means over the pairs of runs
of the median difference of the camera poses:

| Sequence | Runs (ROS 1 / ROS 2) | Quantity | ROS 1 – ROS 1 | ROS 2 – ROS 2 | ROS 1 – ROS 2 | p |
|---|---|---|---|---|---|---|
| `CBD_Building_01` (FAST-LIVO2) | 4 / 4 | position after alignment | 4.0 mm | 3.6 mm | 3.8 mm | 0.66 |
| | | motion in 1 s | 3.7 mm | 3.7 mm | 3.8 mm | 0.14 |
| `tuhh_day_02` (MCD) | 10 / 9 | position after alignment | 73 mm | 52 mm | 66 mm | 0.19 |
| | | motion in 1 s | 5.9 mm | 5.6 mm | 5.7 mm | 0.93 |

p is from a permutation test of whether runs of different versions differ more than runs of one version. The runs of
`tuhh_day_02` were made in two rounds. The first one (5 / 4 runs) showed a difference of the position (p = 0.016), so we
repeated the test with new runs (5 / 5), which did not confirm it (p = 0.37). The ROS 2 runs of `tuhh_day_02` were made with a
build that uses the native compiler options, PCL 1.13 and OpenCV 4.7 instead of the versions of Ubuntu 24.04.

With the LiDAR and the IMU only (`odometry_mode: 0`) and `COCO_LIC_NATIVE=ON`, the trajectories of both versions on `tuhh_day_02`
are equal to within 0.02 mm for the first 5 to 14 s, depending on the pair of runs. Two runs under ROS 1 separate after 5 to 9 s.
With the default options, the different rounding leads to differences of millimeters from the start.

## How it works

| File | Content |
|---|---|
| [`src/ros1_compat.h`](src/ros1_compat.h) | the parts of `roscpp`, `rosbag`, `tf`, `cv_bridge`, `pcl_conversions` and the messages that Coco-LIC uses, on top of `rclcpp` and `rosbag2` |
| [`src/node.cpp`](src/node.cpp) | the main program with the parameters of the launch file |
| [`CMakeLists.txt`](CMakeLists.txt) | makes the headers that Coco-LIC includes (`ros/ros.h`, ...), all of which are `ros1_compat.h` |
| [`scripts/convert_bags.py`](scripts/convert_bags.py) | ROS 1 bags to one ROS 2 bag |

- The Livox message is decoded by the interface layer. The packages of the Livox drivers are not needed, and bags with
  `livox_ros_driver`, `livox_ros_driver2` and `livox_interfaces` messages can be read.
- A thread of Coco-LIC never ends, which makes the original program abort when it exits. Here the program ends as soon as the
  results are written.
- Not provided: the messages that Coco-LIC defines itself (`/path_raw`, `/path_est`, `/imu_raw_array`, `feature_cloud`, ...).

The tests of the conversion need no ROS: `pip install pytest rosbags && pytest`.

## Citation

```bibtex
@article{lang2023coco,
  title={Coco-LIC: continuous-time tightly-coupled LiDAR-inertial-camera odometry using non-uniform B-spline},
  author={Lang, Xiaolei and Chen, Chao and Tang, Kai and Ma, Yukai and Lv, Jiajun and Liu, Yong and Zuo, Xingxing},
  journal={IEEE Robotics and Automation Letters},
  year={2023},
  publisher={IEEE}
}
```

## License

[GPL-3.0](LICENSE), like Coco-LIC. The submodule is not part of this repository and keeps its own terms: some of its files, in
particular those in `src/camera/`, come from [R3LIVE](https://github.com/hku-mars/r3live), whose authors ask to be contacted
about commercial use.

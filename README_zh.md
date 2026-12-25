<h1 align="center">Coco-LIC 的 ROS 2 版本</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros" alt="ROS 2 Jazzy"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-blue" alt="License: GPL-3.0"></a>
  <a href="https://github.com/hudiwens/Coco-LIC-ros2/actions/workflows/ci.yml"><img src="https://github.com/hudiwens/Coco-LIC-ros2/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

<p align="center"><a href="README.md">English</a> | <b>简体中文</b></p>

[Coco-LIC](https://github.com/APRIL-ZJU/Coco-LIC) 是用非均匀 B 样条表示轨迹的激光雷达–惯性–相机里程计（Lang 等，RA-L
2023），原版基于 ROS 1。本仓库在**不修改其源码**的前提下，让它在 **Ubuntu 24.04 的 ROS 2 Jazzy** 上编译运行：原仓库以固定版本的
子模块引入，它用到的 ROS 1 类由一个很小的接口层提供。

这是非官方移植。里程计本身是 Coco-LIC 作者的工作，使用时请[引用](#引用)他们的论文。

- 估计结果与 ROS 1 版一致，差异不超过同一版本多次运行之间的波动（见[对比](#与-ros-1-的对比)）
- 支持 Livox 激光雷达（`CustomMsg`）和使用 `PointCloud2` 消息的激光雷达，支持原始图像和压缩图像
- 不安装 ROS 也能转换 ROS 1 的数据包，包括 Livox 消息
- 可以不丢消息地录制 [Gaussian-LIC 和 Gaussian-LIC2](https://github.com/APRIL-ZJU/Gaussian-LIC) 的输入
- 附带 [MCD 数据集](https://mcdviral.github.io/)手持序列的配置

与原版相同，它读取录制好的数据包，不能实时订阅话题。

## 安装

```bash
git clone --recursive https://github.com/hudiwens/Coco-LIC-ros2.git && cd Coco-LIC-ros2
```

**使用 Docker**，不需要 GPU。默认用 4 个任务并行编译，约需 10 GB 内存；内存不够时加上 `--build-arg BUILD_JOBS=1`，约需 4 GB。

```bash
docker build -t coco-lic-ros2 .
docker run --rm -it -v /path/to/data:/data coco-lic-ros2
```

**不使用 Docker**（Ubuntu 24.04 + ROS 2 Jazzy）：先安装 [Dockerfile](Dockerfile) 中列出的软件包，再按其中的命令安装 Ceres 2.0.0。
Ubuntu 24.04 自带的 Ceres 2.2 无法编译 Coco-LIC。然后把仓库克隆到工作空间的 `src/` 下编译：

```bash
colcon build --packages-select coco_lic --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

**编译选项。** 加上 `-DCOCO_LIC_NATIVE=ON`（Docker：`--build-arg COCO_LIC_NATIVE=ON`）后，程序会针对本机处理器编译。原版通常也是
如此：它要求的 PCL 1.13 如果从源码编译，就会把这些选项传给它。这样舍入误差与原版相同。默认选项则能在所有支持 SSE4.2 的处理器上运行。

## 使用

**1. 转换数据包**（如果是 ROS 1 的数据包）。脚本只需要 Python 和 `pip install rosbags`；在容器中的命令是
`/opt/rosbags/bin/python /ws/src/coco-lic-ros2/scripts/convert_bags.py`。

```bash
python3 scripts/convert_bags.py --out /data/CBD_Building_01 /data/CBD_Building_01.bag
```

多个数据包（例如每个传感器一个）会合并成一个。用 `--topics`、`--start` 和 `--duration` 可以只取一部分。
Coco-LIC 的开始时间从新数据包的第一条消息算起，它可能比原数据包的第一条消息晚；脚本会输出相差的时间。

**2. 运行 Coco-LIC。**

```bash
ros2 launch coco_lic odometry.launch.py config:=fastlivo2 bag:=/data/CBD_Building_01 output:=/data/results
```

| 参数 | 含义 |
|---|---|
| `config` | 配置的名称（见下表），或自己的 `config/ct_odometry_*.yaml` 的路径 |
| `bag` | ROS 2 数据包的目录 |
| `start`、`duration` | 使用数据包的哪一段（秒），默认取配置文件中的值 |
| `output` | 保存轨迹 `<数据包名>_LICO.txt` 的目录：IMU 位姿，100 Hz，TUM 格式 |
| `recording` | 把 Gaussian-LIC 的输入录制到这个新的 ROS 2 数据包，需要配置中 `if_3dgs` 为 true |

| 配置 | 数据集 | 激光雷达 | 是否用本移植版测试过 |
|---|---|---|---|
| `fastlivo2` | [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) | Livox Avia | 是 |
| `mcd` | [MCD](https://mcdviral.github.io/)，手持设备（`tuhh_*`） | Ouster OS1-64 | 是 |
| `fastlivo` | [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) | Livox Avia | 否 |
| `r3live` | [R3LIVE](https://github.com/ziv-lin/r3live_dataset) | Livox Avia | 否 |
| `viral` | [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) | Ouster，16 线 | 否 |
| `lvisam` | [LVI-SAM](https://github.com/TixiaoShan/LVI-SAM) | Velodyne VLP-16 | 否 |
| `m2dgr` | [M2DGR](https://github.com/SJTU-ViSYS/M2DGR) | Velodyne，32 线 | 否 |

除 `mcd` 外都是 Coco-LIC 自带的配置。如果您运行过尚未测试的配置，欢迎在 issue 中告诉我们结果。

**使用自己的数据。** 复制 Coco-LIC 的 `config/`，修改话题、标定和 IMU 噪声，再用
`config:=/path/to/config/ct_odometry_mine.yaml` 指定主配置文件。目录名必须是 `config`，因为 Coco-LIC 在这个目录下查找其余文件。
开始时设备应保持静止，IMU 在这段时间内初始化。

**在 RViz 中**可以查看标准类型的话题，例如 `/spline/trajectory`、`/track_img` 和 `/pose_for_gs`。

## 与 ROS 1 的对比

Coco-LIC 的结果不是确定的：同一个数据包运行两次，结果也会不同，在 ROS 1 下同样如此。因此两个版本都运行了多次，再把版本之间的差异与同一
版本各次运行之间的差异相比较。表中的数值是相机位姿差异的中位数，再对所有运行对取平均：

| 序列 | 运行次数（ROS 1 / ROS 2） | 比较的量 | ROS 1 – ROS 1 | ROS 2 – ROS 2 | ROS 1 – ROS 2 | p |
|---|---|---|---|---|---|---|
| `CBD_Building_01`（FAST-LIVO2） | 4 / 4 | 对齐后的位置 | 4.0 mm | 3.6 mm | 3.8 mm | 0.66 |
| | | 1 秒内的运动 | 3.7 mm | 3.7 mm | 3.8 mm | 0.14 |
| `tuhh_day_02`（MCD） | 10 / 9 | 对齐后的位置 | 73 mm | 52 mm | 66 mm | 0.19 |
| | | 1 秒内的运动 | 5.9 mm | 5.6 mm | 5.7 mm | 0.93 |

p 来自置换检验，检验的是不同版本之间的差异是否大于同一版本内部的差异。`tuhh_day_02` 的运行分两轮完成。第一轮（5 / 4 次）的位置有差异
（p = 0.016），于是用新的运行（5 / 5 次）重复了检验，差异没有得到证实（p = 0.37）。`tuhh_day_02` 的 ROS 2 运行采用
针对本机处理器的编译选项，并使用 PCL 1.13 和 OpenCV 4.7，而不是 Ubuntu 24.04 自带的版本。

只使用激光雷达和 IMU（`odometry_mode: 0`）并设置 `COCO_LIC_NATIVE=ON` 时，两个版本在 `tuhh_day_02` 上的轨迹在前 5 到 14 秒内相差不超过
0.02 mm，具体时长取决于比较的是哪两次运行。ROS 1 下的两次运行在 5 到 9 秒后也会分开。使用默认选项时，舍入误差不同，
从一开始就有毫米级的差异。

## 实现方式

| 文件 | 内容 |
|---|---|
| [`src/ros1_compat.h`](src/ros1_compat.h) | 用 `rclcpp` 和 `rosbag2` 实现 Coco-LIC 用到的 `roscpp`、`rosbag`、`tf`、`cv_bridge`、`pcl_conversions` 和各种消息 |
| [`src/node.cpp`](src/node.cpp) | 主程序，读取启动文件的参数 |
| [`CMakeLists.txt`](CMakeLists.txt) | 生成 Coco-LIC 包含的头文件（`ros/ros.h` 等），它们都指向 `ros1_compat.h` |
| [`scripts/convert_bags.py`](scripts/convert_bags.py) | 把 ROS 1 数据包转换成一个 ROS 2 数据包 |

- Livox 消息由接口层直接解码，不需要安装 Livox 驱动；`livox_ros_driver`、`livox_ros_driver2` 和 `livox_interfaces` 的消息都能读取。
- Coco-LIC 有一个不会结束的线程，原程序因此在退出时异常终止；这里在结果写完后立即退出。
- 没有提供 Coco-LIC 自定义的消息（`/path_raw`、`/path_est`、`/imu_raw_array`、`feature_cloud` 等）。

转换脚本的测试不需要 ROS：`pip install pytest rosbags && pytest`。

## 引用

```bibtex
@article{lang2023coco,
  title={Coco-LIC: continuous-time tightly-coupled LiDAR-inertial-camera odometry using non-uniform B-spline},
  author={Lang, Xiaolei and Chen, Chao and Tang, Kai and Ma, Yukai and Lv, Jiajun and Liu, Yong and Zuo, Xingxing},
  journal={IEEE Robotics and Automation Letters},
  year={2023},
  publisher={IEEE}
}
```

## 许可证

与 Coco-LIC 相同，采用 [GPL-3.0](LICENSE)。子模块不属于本仓库，遵循它自己的条款：其中部分文件（尤其是 `src/camera/` 下的）来自
[R3LIVE](https://github.com/hku-mars/r3live)，其作者要求商业使用前先与他们联系。

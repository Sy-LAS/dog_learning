我先检索一下 FAST-LIO2 的相关背景信息，以便更准确地理解并翻译其中的专业术语。
> ROS2 分支仓库维护者：[Ericsiii](https://github.com/Ericsii)
## 相关工作与扩展应用
**SLAM：**
1. [ikd-Tree](https://github.com/hku-mars/ikd-Tree)：一种用于三维 kNN 搜索的先进动态 KD 树。
2. [R2LIVE](https://github.com/hku-mars/r2live)：一种以 FAST-LIO 作为激光-惯性前端的高精度激光-惯性-视觉融合工作。
3. [LI_Init](https://github.com/hku-mars/LiDAR_IMU_Init)：一个鲁棒的、实时的激光雷达-IMU 外参初始化与时间同步工具包。
4. [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：FAST-LIO 与**重定位**功能模块的集成。
**控制与规划：**
5. [IKFOM](https://github.com/hku-mars/IKFoM)：一个用于快速高精度流形上卡尔曼滤波的工具箱。
6. [无人机动态障碍物规避](https://github.com/hku-mars/dyn_small_obs_avoidance)：FAST-LIO 在机器人规划中的一种实现。
7. [无人地面车辆演示](https://www.youtube.com/watch?v=wikgrQbE6Cs)：基于可微流形的模型预测控制轨迹跟踪。
8. [Bubble Planner](https://arxiv.org/abs/2202.12177)：使用滚动走廊规划高速平滑四旋翼轨迹。
<!-- 10. [**FAST-LIVO**](https://github.com/hku-mars/FAST-LIVO): Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry. -->
## FAST-LIO
**FAST-LIO**（快速激光雷达-惯性里程计）是一个计算效率高且鲁棒的激光雷达-惯性里程计软件包。它使用紧耦合的迭代扩展卡尔曼滤波器融合激光雷达特征点与 IMU 数据，可在发生退化的快速运动、噪声或杂乱环境中实现鲁棒导航。本软件包解决了以下关键问题：
1. 用于里程计优化的快速迭代卡尔曼滤波器；
2. 在最稳定的环境中自动初始化；
3. 并行 KD 树搜索以降低计算量；
## FAST-LIO 2.0（2021-07-05 更新）
<!-- ![image](doc/real_experiment2.gif) -->
<!-- [![Watch the video](doc/real_exp_2.png)](https://youtu.be/2OvjGnxszf8) -->
<div align="left">
<img src="doc/real_experiment2.gif" width=49.6% />
<img src="doc/ulhkwh_fastlio.gif" width = 49.6% >
</div>
**相关视频：**  [FAST-LIO2](https://youtu.be/2OvjGnxszf8)，  [FAST-LIO1](https://youtu.be/iYCY6T79oNU)
**流程图：**
<div align="center">
<img src="doc/overview_fastlio2.svg" width=99% />
</div>
**新特性：**
1. 使用 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 进行增量式建图，实现更快的速度和超过 100Hz 的激光雷达频率。
2. 在原始激光雷达点上直接进行里程计（扫描到地图），无需特征提取（可禁用特征提取），精度更高。
3. 由于不再需要特征提取，FAST-LIO2 可支持多种类型的激光雷达，包括旋转式（Velodyne、Ouster）和固态（Livox Avia、Horizon、MID-70）激光雷达，并可轻松扩展以支持更多激光雷达。
4. 支持外部 IMU。
5. 支持基于 ARM 的平台，包括 Khadas VIM3、Nvidia TX2、Raspberry Pi 4B（8G 内存）。
**相关论文**： 
[FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/Fast_LIO_2.pdf)
[FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter](https://arxiv.org/abs/2010.08196)
**贡献者**
[Wei Xu 徐威](https://github.com/XW-HKU)，[Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)，[Dongjiao He 贺东娇](https://github.com/Joanna-HE)，[Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)，[Jiarong Lin 林家荣](https://github.com/ziv-lin)，[Zheng Liu 刘政](https://github.com/Zale-Liu), [Borong Yuan](https://github.com/borongyuan)
<!-- <div align="center">
    <img src="doc/results/HKU_HW.png" width = 49% >
    <img src="doc/results/HKU_MB_001.png" width = 49% >
</div> -->
## 1. 前提条件
### 1.1 **Ubuntu** 和 **ROS**
**Ubuntu >= 20.04**
从 apt 默认安装的 PCL 和 Eigen 已足以让 FAST-LIO 正常工作。
ROS >= Foxy（推荐使用 ROS-Humble）。[ROS 安装](https://docs.ros.org/en/humble/Installation.html)
### 1.2. **PCL && Eigen**
PCL    >= 1.8，请参考 [PCL 安装](https://pointclouds.org/downloads/#linux)。
Eigen  >= 3.3.4，请参考 [Eigen 安装](http://eigen.tuxfamily.org/index.php?title=Main_Page)。
### <span id="1.3">1.3. **livox_ros_driver2**</span>
请参考 [livox_ros_driver2 安装](https://github.com/Livox-SDK/livox_ros_driver2)。
也可以使用我修改过的 [livox_ros_driver2](https://github.com/Ericsii/livox_ros_driver2/tree/feature/use-standard-unit)。
*备注：*
- 由于 FAST-LIO 必须优先支持 Livox 系列激光雷达，因此在运行任何 FAST-LIO launch 文件之前，必须安装并 **source** livox_ros_driver。
- 如何 source？最简单的方法是将 ``` source $Livox_ros_driver_dir$/devel/setup.bash ``` 这一行添加到 ``` ~/.bashrc ``` 文件末尾，其中 ``` $Livox_ros_dir$ ``` 是 livox ros driver 工作空间的目录（如果完全按照 livox 官方文档操作，应为 ``` ws_livox ``` 目录）。
## 2. 编译
克隆仓库并使用 colcon 编译：
```bash
    cd <ros2_ws>/src # 进入 ros2 工作空间目录
    git clone https://github.com/Ericsii/FAST_LIO_ROS2.git --recursive
    cd ..
    rosdep install --from-paths src --ignore-src -y
    colcon build --symlink-install
    . ./install/setup.bash # 如果使用 zsh，则使用 setup.zsh
```
- **请记住在编译前 source livox_ros_driver（遵循 [1.3 livox_ros_driver](#1.3)）**
- 如果想使用自定义编译的 PCL，请在 ~/.bashrc 中添加以下行
```export PCL_ROOT={CUSTOM_PCL_PATH}```
## 3. 直接运行
注意：
A. 请确保 IMU 和激光雷达已**同步**，这很重要。
B. 警告信息 "Failed to find match for field 'time'." 表示 rosbag 文件中缺少每个激光雷达点的时间戳。这对于前向传播和反向传播很重要。
C. 如果外参已知，建议将 **extrinsic_est_en** 设为 false。关于外参初始化，请参考我们最近的工作：[**Robust Real-time LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init)。
### 3.1 使用 ros launch 运行
按照 [Livox-ros-driver2 安装](https://github.com/Livox-SDK/livox_ros_driver2) 将电脑连接到 Livox 激光雷达，然后
```bash
cd <ros2_ws>
. install/setup.bash # 如果使用 zsh，则使用 setup.zsh
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml
```
根据需要将 `config_file` 参数更改为 config 目录下的其他 yaml 文件。
启动 livox ros driver。以 MID360 为例。
```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```
- 对于 Livox 系列，FAST-LIO 仅支持由 ``` livox_lidar_msg.launch ``` 采集的数据，因为只有其 ``` livox_ros_driver2/CustomMsg ``` 数据结构能产生每个激光雷达点的时间戳，这对运动去畸变非常重要。``` livox_lidar.launch ``` 目前无法产生它。
- 如果想更改帧率，请在编译 livox_ros_driver 包之前修改 [livox_ros_driver](https://github.com/Livox-SDK/livox_ros_driver2) 的 [livox_lidar_msg.launch](https://github.com/Livox-SDK/livox_ros_driver/blob/master/livox_ros_driver2/launch/livox_lidar_msg.launch) 中的 **publish_freq** 参数。
### 3.2 带外部 IMU 的 Livox 系列
mapping_avia.launch 理论上支持 mid-70、mid-40 或其他 Livox 系列激光雷达，但在运行前需要设置一些参数：
编辑 ``` config/avia.yaml ``` 设置以下参数：
1. 激光雷达点云话题名：``` lid_topic ```
2. IMU 话题名：``` imu_topic ```
3. 平移外参：``` extrinsic_T ```
4. 旋转外参：``` extrinsic_R ```（仅支持旋转矩阵）
- FAST-LIO 中的外参定义为激光雷达在 IMU 体系（即 IMU 为基坐标系）中的位姿（位置和旋转矩阵）。它们可在官方手册中找到。
- FAST-LIO 为 Livox 激光雷达提供了一种简单的软件时间同步，将参数 ```time_sync_en``` 设为 true 即可开启。但**只有在确实无法实现外部时间同步时**才开启，因为软件时间同步无法保证精度。
### 3.4 PCD 文件保存
1. 在配置文件中启用 `pcd_save.pcd_save_en`，并将 `map_file_path` 设置为地图保存路径。
2. 按照 README 启动 fastlio2。
3. 打开 RQt 并切换到 `Plugins->Services->Service Caller`。触发服务 `/map_save`，即可生成 pcd 地图文件
```pcl_viewer scans.pcd``` 可以可视化点云。
*pcl_viewer 使用技巧：*
- 在 pcl_viewer 运行时按键盘 1、2、3、4、5 可更改可视化/着色内容。
```
    1 为全部随机
    2 为 X 值
    3 为 Y 值
    4 为 Z 值
    5 为强度
```
## 4. Rosbag 示例
### 4.1 Livox Avia Rosbag
`<div align="left">`
`<img src="doc/results/HKU_LG_Indoor.png" width=47% />`
`<img src="doc/results/HKU_MB_002.png" width = 51% >`
文件：可从 [google drive](https://drive.google.com/drive/folders/1CGYEJ9-wWjr8INyan6q1BZz_5VtGB-fP?usp=sharing) 下载 **!!!此 ros1 bag 应转换为 ros2!!!**
运行：
```bash
ros2 launch fast_lio mapping.launch.py config_path:=<path_to_your_config_file>
ros2 bag play <your_bag_dir>
```
### 4.2 Velodyne HDL-32E Rosbag
**NCLT 数据集**：原始 bin 文件可在[此处](http://robots.engin.umich.edu/nclt/)找到。
我们提供了 [Rosbag 文件](https://drive.google.com/drive/folders/1VBK5idI1oyW0GC_I_Hxh63aqam3nocNK?usp=sharing) 和 [一个 python 脚本](https://drive.google.com/file/d/1leh7DxbHx29DyS1NJkvEfeNJoccxH7XM/view) 来生成 Rosbag 文件：```python3 sensordata_to_rosbag_fastlio.py bin_file_dir bag_name.bag``` **!!!此 ros1 bag 应转换为 ros2!!!** 要将 ros1 bag 转换为 ros2 bag，请参考文档 [Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)
    
运行：
```
roslaunch fast_lio mapping_velodyne.launch
rosbag play YOUR_DOWNLOADED.bag
```
## 5.在无人机上的实现
为了验证 FAST-LIO 在实际移动机器人中的鲁棒性和计算效率，我们搭建了一架小型四旋翼，可搭载视场角 70 度的 Livox Avia 激光雷达和搭载 1.8 GHz Intel i7-8550U CPU 和 8 G 内存的 DJI Manifold 2-C 机载计算机，如下图所示。
该无人机的主要结构为 3D 打印（铝或 PLA），.stl 文件未来将开源。
<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>
## 6.致谢
感谢 LOAM（J. Zhang 和 S. Singh. LOAM: Lidar Odometry and Mapping in Real-time）、[Livox_Mapping](https://github.com/Livox-SDK/livox_mapping)、[LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) 和 [Loam_Livox](https://github.com/hku-mars/loam_livox)。

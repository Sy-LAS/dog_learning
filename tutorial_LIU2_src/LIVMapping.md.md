## LIVMapper.cpp 文件讲解

### 大致思路
该文件是FAST-LIVO2系统的顶层协调类实现。它负责管理系统的整个生命周期，包括**数据同步、预处理、SLAM模式切换（LIO/VIO/LIVO）、结果发布与保存**。它充当了传感器数据与底层算法模块（如IMU处理、VIO管理、地图管理）之间的桥梁。

### 核心目的
1.  **传感器数据管理**：接收LiDAR、IMU和图像数据，并进行时间戳同步和缓冲。
2.  **流程调度**：根据配置（是否开启图像、是否开启IMU等）决定系统的运行模式（纯LiDAR里程计LO、激光-惯性里程计LIO、激光-惯性-视觉里程计LIVO）。
3.  **算法集成**：协调预处理、IMU预积分、视觉里程计（VIO）和激光里程计（LIO）模块的执行顺序。

### 依赖和留给其他文件的接口
**依赖**：
- ROS（话题订阅/发布、参数服务器）
- OpenCV（图像处理）
- PCL（点云类型）
- `VoxelMapManager`（体素地图管理）
- `VIOManager`（视觉里程计管理）
- `ImuProcess`（IMU预积分）
- `Preprocess`（LiDAR预处理）

**接口**：
- 公有方法：`run`（主循环）、`initializeSubscribersAndPublishers`（IO初始化）。
- 回调函数：`livox_pcl_cbk`, `standard_pcl_cbk`, `imu_cbk`, `img_cbk`（ROS消息回调）。

### 实现步骤要点
1.  **初始化阶段**：
    - `readParameters`：从ROS参数服务器读取所有配置参数（传感器话题、外参、算法参数等）。
    - `initializeComponents`：初始化各个子模块（IMU处理器、VIO管理器、体素地图管理器），配置外参矩阵。
2.  **数据同步与缓冲**：
    - 回调函数将接收到的数据存入**双端队列缓冲区**。
    - `sync_packages`：核心同步逻辑。根据SLAM模式，寻找LiDAR、IMU、图像数据之间的时间对齐关系，切割LiDAR点云以匹配图像曝光时间，打包成 `MeasureGroup` 结构。
3.  **主循环流程** (`run` 函数)：
    - 调用 `ros::spinOnce` 处理回调。
    - `sync_packages` 尝试获取一组同步测量数据。
    - `processImu`：执行IMU状态预测和预积分。
    - `stateEstimationAndMapping`：根据标志位分发任务。
        - **LIO模式**：对点云进行降采样，调用 `VoxelMapManager` 进行状态估计和地图更新，发布里程计和点云。
        - **VIO模式**：调用 `VIOManager` 处理图像帧，进行光流跟踪和位姿优化，更新状态。
4.  **辅助功能**：
    - `handleFirstFrame` & `gravityAlignment`：处理首帧数据和重力对齐。
    - `publish_*` 系列函数：发布轨迹、里程计、点云地图等可视化信息。
    - `savePCD`：将全局地图保存为PCD文件，支持COLMAP输出格式。

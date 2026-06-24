## main.cpp 文件讲解

### 大致思路
这是程序的入口文件，逻辑非常简洁。主要负责初始化ROS节点环境，实例化核心算法类 `LIVMapper`，并启动节点的运行循环。

### 核心目的
作为FAST-LIVO2系统的启动点，负责算法实例的创建和生命周期的管理，确保节点在ROS架构下正常运行。

### 依赖和留给其他文件的接口
**依赖**：
- ROS核心库
- `LIVMapper.h`（核心算法类的头文件）
- `image_transport`（图像传输功能）

**接口**：
- `main` 函数：程序的唯一入口。

### 实现步骤要点
1.  **ROS初始化**：调用 `ros::init` 初始化ROS节点，节点名为 "laserMapping"。
2.  **创建句柄**：实例化 `ros::NodeHandle` 用于参数管理和通信，以及 `image_transport::ImageTransport` 用于图像话题的处理。
3.  **实例化算法对象**：创建 `LIVMapper` 对象 `mapper`，传入节点句柄，完成算法内部参数、订阅者、发布者的初始化。
4.  **初始化IO**：调用 `mapper.initializeSubscribersAndPublishers`，建立与传感器（LiDAR, IMU, Camera）的数据连接。
5.  **运行主循环**：调用 `mapper.run()`，进入算法的主处理循环，开始处理数据并进行SLAM。

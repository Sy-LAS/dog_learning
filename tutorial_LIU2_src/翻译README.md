FAST-LIVO2
FAST-LIVO2：快速、直接的激光雷达-惯性-视觉里程计
📢 新闻
🔓 2025-01-23：代码发布！
🎉 2024-10-01：被 T-RO '24 录用！
🚀 2024-07-02：有条件录用。
📬 联系方式
如有进一步咨询或需要帮助，请联系 zhengcr@connect.hku.hk。
1. 引言
FAST-LIVO2 是一个高效且准确的激光雷达-惯性-视觉融合定位与建图系统，在严重退化环境中展现出实时三维重建和机载机器人定位的巨大潜力。
开发者：Chunran Zheng 
<div align="center">
<img src="pics/Framework.png" width = 100% >
</div>
1.1 相关视频
我们的配套视频现已在 Bilibili 和 YouTube 上发布。
1.2 相关论文
FAST-LIVO2：快速、直接的激光雷达-惯性-视觉里程计
FAST-LIVO2 在资源受限平台上的应用
FAST-LIVO：快速紧耦合稀疏-直接激光雷达-惯性-视觉里程计
FAST-Calib：一秒钟完成激光雷达-相机外参标定
1.3 我们的硬件同步设备
我们开源了我们的手持设备，包括CAD文件、同步方案、STM32源代码、接线说明和传感器ROS驱动。请在以下仓库获取这些资源：LIV_handhold。
1.4 我们的相关数据集：FAST-LIVO2数据集
我们用于评估的相关数据集 FAST-LIVO2-Dataset 也已在线提供。
1.5 我们的激光雷达-相机标定方法
推荐使用 FAST-Calib 工具包。其输出的外参可以直接填写到YAML文件中。
2. 前提条件
2.1 Ubuntu 和 ROS
Ubuntu 18.04~20.04。ROS 安装。
2.2 PCL && Eigen && OpenCV
PCL>=1.8，请遵循 PCL 安装。
Eigen>=3.3.4，请遵循 Eigen 安装。
OpenCV>=4.2，请遵循 OpenCV 安装。
2.3 Sophus
安装非模板/仅双精度版本的Sophus。
`git clone https://github.com/strasdat/Sophus.git`
`cd Sophus`
`git checkout a621ff`
`mkdir build && cd build && cmake ..`
`make`
`sudo make install`
2.4 Vikit
Vikit 包含我们所需的相机模型、一些数学和插值函数。Vikit 是一个 catkin 项目，因此，请将其下载到您的 catkin 工作空间源文件夹中。
# 与 fast-livo1 中使用的版本不同
`cd catkin_ws/src`
`git clone https://github.com/xuankuzcr/rpg_vikit.git` 
3. 构建
克隆仓库并执行 catkin_make：
`cd ~/catkin_ws/src`
`git clone https://github.com/hku-mars/FAST-LIVO2`
`cd ../`
`catkin_make`
`source ~/catkin_ws/devel/setup.bash`
4. 运行示例
从 Global-LVBA 第四节下载 FAST-LIVO2 数据集。
`roslaunch fast_livo mapping_avia.launch`
`rosbag play YOUR_DOWNLOADED.bag`
5. 许可证
本软件包的源代码根据 GPLv2 许可证发布。如需商业使用，请联系我 zhengcr@connect.hku.hk 和张福教授 fuzhang@hku.hk 讨论替代许可证。
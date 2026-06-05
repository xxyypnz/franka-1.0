# Franka 抓取链路技术报告

## 示例任务

任务：让 Franka 抓取桌面上的杯子。

当前工程使用的不是 PI0.5/VLA，而是一条确定性的机器人抓取链路：

```text
RealSense RGB-D
-> robot_grasp.py 生成点云
-> AnyGrasp 推理抓取姿态
-> TF + 手眼标定转换坐标
-> MoveIt2 规划轨迹
-> ros2_control / Franka 驱动执行
```

## 流程概述

当 `robot_grasp.py` 决定执行一次杯子抓取时，它不会直接控制机械臂，也不会直接从相机“请求点云”。它首先订阅 RealSense 节点发布的 RGB 图、深度图和相机内参，在本地把深度图反投影为相机坐标系下的点云；随后通过 ZMQ 将点云发送给 AnyGrasp 推理服务，得到一组相机坐标系下的抓取候选；接着借助 TF 中的 `fr3_link0 -> fr3_hand_tcp` 和配置文件中的手眼标定矩阵 `T_ee_cam`，把抓取姿态转换到 Franka 基座坐标系；最后将目标抓取位姿交给 MoveIt2 进行运动规划，并通过 ros2_control 与 Franka 硬件接口完成真实执行。

## 模块分工

### 1. RealSense：提供视觉输入

启动模块：

```text
终端 2: realsense2_camera
```

作用：

```text
发布 RGB 图、深度图和 CameraInfo
```

关键 topic：

```text
/camera/camera/color/image_raw
/camera/camera/depth/image_rect_raw
/camera/camera/color/camera_info
/camera/camera/depth/camera_info
```

技术点：

```text
RealSense 只负责提供原始 RGB-D 数据，不负责识别杯子，也不负责生成抓取姿态。
```

### 2. robot_grasp.py：主控与数据编排

启动模块：

```text
终端 4: robot_grasp.py
```

作用：

```text
订阅 RGB-D
生成点云
调用 AnyGrasp
执行坐标变换
过滤抓取候选
发布可视化
在真抓模式下调用 MoveIt2 执行
```

核心逻辑：

```text
depth + CameraInfo -> points
RGB -> colors
points/colors -> AnyGrasp
grasps_cam -> grasps_base
best grasp -> MoveIt2
```

技术点：

```text
它是系统编排中心，但不是深度学习推理服务，也不是机械臂底层控制器。
```

### 3. AnyGrasp Server：生成抓取候选

启动模块：

```text
终端 3: anygrasp_server.py
```

通信方式：

```text
ZMQ REP server: tcp://localhost:5560
```

输入：

```text
相机系点云 points
点云颜色 colors
相机系工作空间 lims
```

输出：

```text
translation
rotation_matrix
width
score
```

技术点：

```text
AnyGrasp 被独立放在 conda 环境中运行，避免 PyTorch、CUDA、MinkowskiEngine、gsnet.so 等重型依赖污染 ROS2 系统 Python 环境。
```

这是本工程的重要工程亮点：

```text
ROS2 主控进程
  <-> ZMQ
AnyGrasp 深度学习推理进程
```

通过进程隔离，系统既能稳定运行 ROS2/MoveIt，又能使用复杂的 GPU 推理环境。

### 4. TF + 手眼标定：把相机抓取变成机器人抓取

参与模块：

```text
robot_state_publisher
franka_robot_state_broadcaster
robot_grasp.py 的 CoordTransformer
camera.yaml 中的 T_ee_cam
```

AnyGrasp 输出的是相机坐标系下的抓取：

```text
T_grasp_cam
```

机械臂执行需要基座坐标系下的抓取：

```text
T_grasp_base
```

当前 eye-in-hand 模型使用：

```text
T_base_cam = T_base_ee @ T_ee_cam
T_grasp_base = T_base_cam @ T_grasp_cam
```

其中：

```text
T_base_ee
  来自 TF: fr3_link0 -> fr3_hand_tcp

T_ee_cam
  来自 camera.yaml 的手眼标定矩阵
```

技术点：

```text
这是视觉坐标和机器人坐标之间的桥梁。抓取点是否落在真实桌面上，主要取决于手眼标定、TF frame 和相机安装是否一致。
```

### 5. MoveIt2：规划机械臂如何到达抓取位姿

启动模块：

```text
终端 1: move_group
```

作用：

```text
接收目标关节或目标末端位姿
读取当前机器人状态
进行运动规划
输出可执行轨迹
```

`robot_grasp.py` 调用的接口包括：

```text
/move_action
/compute_cartesian_path
/execute_trajectory
```

技术点：

```text
MoveIt2 不是硬件驱动。它负责规划和轨迹生成，不直接控制电机。
```

在抓取杯子的过程中，MoveIt2 负责：

```text
规划到预抓取位置
规划或执行靠近目标的笛卡尔路径
规划抓取后的抬升动作
```

### 6. ros2_control + FrankaHardwareInterface：执行真实运动

启动模块：

```text
终端 1: ros2_control_node
终端 1: fr3_arm_controller
终端 1: FrankaHardwareInterface
```

作用：

```text
连接 Franka 控制柜 172.16.0.2
加载并激活 FR3 控制器
接收 MoveIt2 轨迹
通过 libfranka / FCI 执行真实控制
```

技术点：

```text
Franka 控制链路要求 FCI active，且机器人必须处于无错误、无 reflex 的安全状态。
```

需要注意：

```text
ros2_control 负责控制器调度和硬件接口管理；
真正的低层实时控制由 Franka 控制柜和 libfranka/FCI 链路承担。
```

因此，更准确的说法是：

```text
ros2_control 将 MoveIt2 的轨迹交给已加载的 Franka 控制器；
FrankaHardwareInterface 通过 FCI 与控制柜通信；
控制柜侧完成严格实时的电机控制与安全监控。
```

### 7. Franka Gripper：完成夹取动作

启动模块：

```text
终端 1: franka_gripper_node
```

作用：

```text
打开夹爪
闭合夹爪
按设定力夹持杯子
```

`robot_grasp.py` 使用的 action：

```text
/franka_gripper/move
/franka_gripper/grasp
```

抓取序列：

```text
开夹
移动到预抓取位姿
低速接近杯子
闭夹
抬升
```

## 技术亮点

### 1. 多进程解耦

系统把控制、视觉、推理拆成多个进程：

```text
终端 1: Franka + MoveIt2
终端 2: RealSense
终端 3: AnyGrasp 推理
终端 4: 主控编排
```

这样每个模块边界清晰，任何环节出错都可以单独定位。

### 2. ROS2 与深度学习环境隔离

AnyGrasp 运行在独立 conda 环境中，ROS2 主控运行在系统 Python 中。二者通过 ZMQ 通信。

优点：

```text
避免 ROS2 Python 与 PyTorch/CUDA/MinkowskiEngine 依赖冲突
推理服务崩溃时不会直接污染 ROS2 控制进程
模型服务可以独立重启和调试
```

### 3. 坐标系统清晰

系统明确区分：

```text
相机坐标系
末端坐标系 fr3_hand_tcp
机器人基座坐标系 fr3_link0
```

核心变换链：

```text
相机系抓取
-> 手眼标定
-> TF
-> 基座系抓取
```

这是视觉抓取能落到真实机械臂上的关键。

### 4. dry-run 机制

`--dry-run` 会完整执行：

```text
取图
点云生成
AnyGrasp 推理
坐标变换
候选过滤
可视化保存
```

但不会移动机械臂。

这使得视觉、标定、推理问题可以在无运动风险下调试。

### 5. 安全分层

系统不是让模型直接控制电机，而是分层执行：

```text
AnyGrasp 只给抓取候选
robot_grasp.py 做过滤和确认
MoveIt2 做规划
ros2_control 做控制器调度
Franka 控制柜做底层安全保护
```

这种结构比“模型直接输出电机命令”更适合真机调试。

## 当前链路不能解决的问题

当前工程可以完成几何抓取，但不是完整 VLA 系统。

它不能直接解决：

```text
理解复杂自然语言任务
自动判断“杯子应该放到哪里”
多步骤任务规划
失败后的自主重试策略
开放世界目标理解
长期记忆和任务级推理
```

这些是 VLA / PI0.5 更适合介入的层。

当前工程能为 VLA / PI0.5 提供：

```text
相机输入
抓取候选
坐标变换
MoveIt2 执行接口
Franka 真机控制底座
```

更合理的系统形态是：

```text
VLA / PI0.5 负责高层任务理解和动作选择
当前工程负责视觉抓取候选、坐标转换和安全执行
```

## 简洁版链路描述

以“抓取桌上的杯子”为例：

```text
RealSense 节点持续发布 RGB-D 图像；
robot_grasp.py 订阅图像并本地生成点云；
点云通过 ZMQ 发送给 AnyGrasp server；
AnyGrasp 返回相机系下的多个抓取候选；
robot_grasp.py 使用 TF 和手眼标定把候选转换到 fr3_link0；
候选经过工作空间和接近角过滤后选出最优抓取；
MoveIt2 根据目标位姿规划机械臂轨迹；
ros2_control 和 FrankaHardwareInterface 将轨迹交给真实 FR3 执行；
franka_gripper_node 控制夹爪闭合并完成抓取。
```

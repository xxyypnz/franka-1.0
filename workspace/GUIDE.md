# xzl 上启动 Franka 抓取链路的目标导向指南

## 最终目标

在 xzl 机器上启动若干程序，让它们协同完成：

```text
RealSense 采集 RGB-D
  -> AnyGrasp 生成抓取候选
  -> robot_grasp.py 做坐标变换和抓取选择
  -> MoveIt2 / Franka ROS2 驱动控制 FR3 机械臂和夹爪
```

你最终需要同时运行 4 个终端：

```text
终端 1: Franka + MoveIt2
终端 2: RealSense 相机
终端 3: AnyGrasp 推理服务
终端 4: 抓取主控 robot_grasp.py
```

当前仓库没有发现 `PI0.5` 相关代码；这里写的是当前仓库已有的 Franka 真机抓取链路。如果后续要接 PI0.5，它应该接在 `robot_grasp.py` 的“抓取候选选择/动作生成”位置。

## 0. Franka 网络前置

代码里 Franka 控制柜 IP 是：

```text
172.16.0.2
```

xzl 当前无线网卡是 `172.25.38.60`，这是实验室/SSH 网络，不负责 Franka 通信。Franka 应该通过另一块有线网卡直连，给该有线网卡配置同网段地址，例如 `172.16.0.1/24`。

把 Franka 控制柜网线插到 xzl 的有线网口后，选择链路起来的那个接口。xzl 当前有两个候选：

```text
enp3s0
eno1
```

如果 Franka 插在 `eno1`：

```bash
sudo ip addr add 172.16.0.1/24 dev eno1
sudo ip link set eno1 up
```

如果 Franka 插在 `enp3s0`：

```bash
sudo ip addr add 172.16.0.1/24 dev enp3s0
sudo ip link set enp3s0 up
```

之后所有 Franka 启动命令继续使用：

```bash
robot_ip:=172.16.0.2
```

## 1. 终端 1：启动 Franka + MoveIt2

目标：启动 FR3 驱动、ros2_control、MoveIt2、RViz、夹爪节点，并发布机器人 TF。

默认使用本仓库自定义 launch。它和官方 `franka_fr3_moveit_config` 基本一致，但额外给末端 `xyz_ee` 加了 5.5 mm 法兰偏移。当前手眼和抓取链路更应该用这条。

```bash
source /opt/ros/humble/setup.bash
source /home/data/pnz/real_robot/colcon_ws/install/setup.bash
ros2 launch anygrasp_fr3_moveit moveit_user_flange.launch.py robot_ip:=172.16.0.2
```

如果你明确不使用 5.5 mm 用户法兰，才用官方 launch：

```bash
source /opt/ros/humble/setup.bash
ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=172.16.0.2
```

不要同时启动自定义 launch 和官方 launch，它们会抢同一套控制器和 ROS 资源。

如果自定义包没编译，先执行一次：

```bash
source /opt/ros/humble/setup.bash
cd /home/data/pnz/real_robot/colcon_ws
colcon build --packages-select anygrasp_fr3_moveit --symlink-install
source install/setup.bash
```

## 2. 终端 2：启动 RealSense 相机

目标：发布 RGB 图、深度图和相机内参，供 `robot_grasp.py` 订阅。

```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

当前 `robot_grasp.py` 默认订阅这些话题，配置在 `/home/data/pnz/real_robot/config/camera.yaml`：

```yaml
camera:
  color_topic: "/camera/camera/color/image_raw"
  depth_topic: "/camera/camera/depth/image_rect_raw"
  color_info_topic: "/camera/camera/color/camera_info"
  depth_info_topic: "/camera/camera/depth/camera_info"
```

如果相机 launch 后话题名不同，直接改 `camera.yaml`，不要先改代码。

## 3. 终端 3：启动 AnyGrasp 推理服务

目标：加载 AnyGrasp 模型，监听本机 ZMQ 端口 `5560`，等待 `robot_grasp.py` 发送点云。

```bash
cd /home/data/pnz/real_robot
bash launch_server.sh
```

这个脚本会执行：

```text
/home/xzl/anaconda3/envs/anygrasp11/bin/python /home/data/pnz/real_robot/anygrasp_server.py
```

如果 xzl 上 conda 路径不是 `/home/xzl/anaconda3/envs/anygrasp11/bin/python`，修改：

```text
/home/data/pnz/real_robot/launch_server.sh
```

推理服务依赖这些文件已经就位：

```text
/home/data/pnz/grasp_detection/gsnet.so
/home/data/pnz/grasp_detection/lib_cxx.so
/home/data/pnz/grasp_detection/license/
/home/data/pnz/grasp_detection/log/checkpoint_detection.tar
```

Python 版本切换时，需要重新复制匹配版本，例如 Python 3.10：

```bash
cd /home/data/pnz/grasp_detection
cp gsnet_versions/gsnet.cpython-310-x86_64-linux-gnu.so gsnet.so
cp ../license_registration/lib_cxx_versions/lib_cxx.cpython-310-x86_64-linux-gnu.so lib_cxx.so
```

## 4. 终端 4：启动抓取主控

目标：从相机拿一帧 RGB-D，生成点云，调用 AnyGrasp 服务，转换到 Franka 基座系，在 RViz 中发布抓取结果，然后按模式决定是否执行机械臂。

### 4.1 先 dry-run

第一次必须先 dry-run，只看推理、坐标变换和可视化，不动机械臂。

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh --dry-run
```

dry-run 成功后会生成：

```text
/home/data/pnz/real_robot/debug_vis/<时间戳>/grasp_overlay_<时间戳>.jpg
```

同时在 RViz 中看这些 topic：

```text
Fixed Frame: fr3_link0
MarkerArray: /anygrasp/grasp_markers
MarkerArray: /anygrasp/best_grasp_3d
PoseStamped: /anygrasp/best_grasp_pose
```

### 4.2 交互式真抓

确认 dry-run 的抓取点和 RViz 姿态合理后，再运行：

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh
```

程序会打印最优抓取，然后问：

```text
是否执行？ [y/N]:
```

输入 `y` 后执行：

```text
回 Home
开夹
移动到预抓取位姿
低速直线接近
闭夹
抬升
```

### 4.3 自动执行

确认链路稳定后才使用：

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh --no-confirm
```

### 4.4 指定目标文本

如果要按文本目标过滤抓取，例如只抓 banana：

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh --dry-run --target-text "banana" --vlm-nbv-root /path/to/vlm_nbv
```

这个模式依赖外部 `vlm_nbv` 里的 GroundingDINO + SAM。当前脚本默认旧路径是：

```text
/home/data/xzl/vlm_nbv
```

如果没有这个工程，不要传 `--target-text`。

## 5. 四个模块之间怎么通信

### 总链路

```text
RealSense ROS2 node
  -> ROS topics
  -> robot_grasp.py
  -> ZMQ localhost:5560
  -> anygrasp_server.py
  -> ZMQ response
  -> robot_grasp.py
  -> TF + hand-eye
  -> MoveIt2 actions/services
  -> Franka ROS2 hardware interface
  -> Franka controller at 172.16.0.2
```

### 终端 1 和 Franka

`moveit_user_flange.launch.py` 中的 `robot_ip:=172.16.0.2` 会传给 Franka ROS2 hardware interface。

通信对象：

```text
xzl 有线网卡 172.16.0.1/24
  -> Franka 控制柜 172.16.0.2
```

这个链路负责真实机械臂状态读取和运动控制。

### 终端 2 和终端 4

RealSense 发布 ROS2 topic：

```text
/camera/camera/color/image_raw
/camera/camera/depth/image_rect_raw
/camera/camera/color/camera_info
/camera/camera/depth/camera_info
```

`robot_grasp.py` 订阅这些 topic，生成点云：

```text
depth + camera_info -> points
color -> colors
```

### 终端 3 和终端 4

`anygrasp_server.py` 在本机监听：

```text
tcp://*:5560
```

`robot_grasp.py` 连接：

```text
tcp://localhost:5560
```

请求内容：

```python
{
  "points": np.ndarray,  # N x 3，相机系，米
  "colors": np.ndarray,  # N x 3，RGB 0~1
  "lims": [xmin, xmax, ymin, ymax, zmin, zmax]
}
```

返回内容：

```python
{
  "grasps": [
    {
      "translation": [x, y, z],
      "rotation_matrix": [[...], [...], [...]],
      "width": float,
      "score": float
    }
  ],
  "error": None
}
```

### 终端 1 和终端 4

`robot_grasp.py` 通过 ROS2 使用 MoveIt2：

```text
/move_action
/compute_cartesian_path
/execute_trajectory
/joint_states
/franka_gripper/grasp
/franka_gripper/move
/tf
```

它把 AnyGrasp 输出的相机系抓取转换成基座系：

```text
T_base_cam = T_base_ee @ T_ee_cam
T_grasp_base = T_base_cam @ T_grasp_cam
```

其中：

```text
T_base_ee 来自 TF: fr3_link0 -> fr3_hand_tcp
T_ee_cam 来自 /home/data/pnz/real_robot/config/camera.yaml
```

## 6. 关键配置文件

### Franka 和手眼

```text
/home/data/pnz/real_robot/config/camera.yaml
```

最重要字段：

```yaml
hand_eye_calibration:
  T_ee_cam: ...

robot:
  robot_ip: "172.16.0.2"
  base_frame: "fr3_link0"
  ee_frame: "fr3_hand_tcp"
  tcp_frame: fr3_hand_tcp
  use_current_pose_for_hand_eye_transform: false
```

### 抓取区域

同一个文件：

```yaml
grasp:
  workspace_cam: [-0.40, 0.40, -0.40, 0.40, 0.05, 1.20]
  top_k: 2
  pre_grasp_offset: 0.15
  lift_height: 0.15
  grasp_force: 30.0

workspace_base:
  x_min: 0.10
  x_max: 0.85
  y_min: -0.55
  y_max: 0.55
  z_min: 0.03
  z_max: 0.80
```

### 安全速度

```text
/home/data/pnz/real_robot/config/safety.yaml
```

当前限速：

```yaml
safety:
  motion_limits:
    max_velocity_scaling: 0.04
    max_acceleration_scaling: 0.04
  approach_limits:
    max_velocity_scaling: 0.04
```

第一次真机实验不要调高。

## 7. 推荐启动顺序

严格按这个顺序：

```text
1. 配 Franka 有线网卡 172.16.0.1/24
2. 终端 1 启动 Franka + MoveIt2
3. 终端 2 启动 RealSense
4. 终端 3 启动 AnyGrasp server
5. 终端 4 运行 --dry-run
6. RViz 和 debug_vis 结果合理后，终端 4 运行交互式真抓
```

对应命令汇总：

```bash
# 终端 1
source /opt/ros/humble/setup.bash
source /home/data/pnz/real_robot/colcon_ws/install/setup.bash
ros2 launch anygrasp_fr3_moveit moveit_user_flange.launch.py robot_ip:=172.16.0.2
```

```bash
# 终端 2
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

```bash
# 终端 3
cd /home/data/pnz/real_robot
bash launch_server.sh
```

```bash
# 终端 4：先 dry-run
cd /home/data/pnz/real_robot
bash launch_grasp.sh --dry-run
```

```bash
# 终端 4：确认后真抓
cd /home/data/pnz/real_robot
bash launch_grasp.sh
```

## 8. 出问题时怎么贴错误给我

按模块贴，不要一次贴所有终端：

```text
模块:
  终端 1 / 终端 2 / 终端 3 / 终端 4

执行命令:
  ...

完整报错:
  ...

当前你期望它做到什么:
  ...
```

最快定位方式：

- Franka 连不上：贴终端 1。
- 没图像：贴终端 2 和终端 4 里获取 RGB-D 的报错。
- AnyGrasp 服务不可达或推理失败：贴终端 3 和终端 4。
- 有抓取但 RViz 位置不对：贴终端 4 的 Top-K 输出和 `debug_vis` 图片路径。
- MoveIt 规划或执行失败：贴终端 1 和终端 4。

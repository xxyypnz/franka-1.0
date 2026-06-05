# robot_grasp.py 阅读指南

目标：快速读懂 `/home/data/pnz/real_robot/robot_grasp.py` 如何把相机、AnyGrasp、TF/手眼标定、MoveIt2 和 Franka 串起来。

这个文件很大，不建议从第 1 行顺读。推荐按“主流程优先，细节按需回看”的方式阅读。

## 一句话总览

`robot_grasp.py` 是终端 4 的主控程序：

```text
RealSense RGB-D
  -> 点云
  -> AnyGrasp server
  -> 抓取候选
  -> 相机系转 fr3_link0 基座系
  -> RViz/debug 图
  -> dry-run 结束或调用 MoveIt2 执行抓取
```

对应启动命令：

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh --dry-run
```

或真抓：

```bash
cd /home/data/pnz/real_robot
bash launch_grasp.sh
```

## 推荐阅读顺序

### 1. 先读入口：`main()`

位置：

```text
robot_grasp.py:2130
```

你先看它做了什么：

```text
解析命令行参数
  --dry-run
  --no-confirm
  --target-text
  --config

加载 camera.yaml / safety.yaml
初始化 rclpy
创建 GraspRobotNode
调用 node.run()
退出时释放 TF listener 和 ROS node
```

要点：

```text
main() 不做抓取逻辑
main() 只负责准备配置和启动主节点
真正流程在 GraspRobotNode.run()
```

### 2. 再读主流程：`GraspRobotNode.run()`

位置：

```text
robot_grasp.py:1874
```

这是全文件最重要的函数。建议完整读 2-3 遍。

它的流程就是终端 4 打印的 Step 1/5 到 Step 5/5：

```text
Step 0: 如果不是 dry-run，先让机械臂回 Home
Step 0.5: 如果传了 --target-text，初始化目标分割器
Step 1: 检查 AnyGrasp ZMQ 服务是否在线
Step 2: 从 RealSense 获取一帧 RGB-D
Step 3: RGB-D -> 点云 -> 发给 AnyGrasp -> 收抓取候选
Step 3.5: 可选，用 GroundingDINO/SAM 按文本目标过滤候选
Step 3.6: 保存抓取投影图 grasp_overlay
Step 4: 相机系抓取 -> 基座系抓取，做 workspace 和接近角过滤
Step 4.5: 发布 RViz marker
Step 5: dry-run 结束；否则询问用户并执行抓取
```

读这个函数时，只要抓住四个变量：

```text
frame
  一帧 RGB-D 和相机内参

points, colors
  从深度图生成的相机系点云

grasps_cam
  AnyGrasp 返回的相机系抓取候选

grasps_base
  转换到 fr3_link0 基座系后的抓取候选
```

## 核心模块怎么对应流程

### 3. 配置加载：`load_config()`

位置：

```text
robot_grasp.py:170
```

它读取：

```text
/home/data/pnz/real_robot/config/camera.yaml
/home/data/pnz/real_robot/config/safety.yaml
```

输出一个扁平化 `cfg` 字典，供后面所有类使用。

重点配置：

```text
camera topics
depth_scale
T_ee_cam
workspace_cam
workspace_base
zmq_port
base_frame
ee_frame
tcp_frame
home_joints
velocity_scaling
```

这里特别注意：

```text
use_inverse=true 时，会对 T_ee_cam 取逆
```

也就是你之前看到的日志：

```text
[Config] use_inverse=true，已取逆得到 T_ee_cam
```

### 4. 相机订阅：`CameraSubscriber`

位置：

```text
robot_grasp.py:279
```

作用：

```text
订阅 RealSense 的彩色图、深度图、CameraInfo
缓存最近一帧
get_frame() 返回 RGBDFrame
```

它订阅的 topic 来自 `camera.yaml`：

```text
color_topic
depth_topic
color_info_topic
depth_info_topic
```

它的输出数据结构是：

```text
RGBDFrame
  color: H x W x 3, uint8
  depth: H x W, float32, 米
  K: 3 x 3 相机内参
```

如果终端 4 报：

```text
无法获取 RGBD 图像
```

优先看这里和终端 2 的 RealSense topic。

### 5. 点云生成：`depth_to_pointcloud()`

位置：

```text
robot_grasp.py:1532
```

作用：

```text
depth + K -> points
color -> colors
```

核心公式：

```text
z = depth
x = (u - cx) / fx * z
y = (v - cy) / fy * z
```

输出：

```text
points: N x 3，相机坐标系，单位米
colors: N x 3，RGB 归一化到 0-1
```

如果点云点数特别少，常见原因：

```text
相机没看到足够深度
物体太近/太远
depth_scale 错
min_depth / max_depth 过滤太严格
```

### 6. AnyGrasp 客户端：`AnyGraspClient`

位置：

```text
robot_grasp.py:560
```

作用：

```text
连接终端 3 的 anygrasp_server.py
地址 tcp://localhost:<zmq_port>
发送 points/colors/lims
接收 grasp candidates
```

相关流程：

```text
is_reachable()
  Step 1/5 探活 AnyGrasp 服务

get_grasps()
  Step 3/5 发送点云，拿回抓取候选
```

返回的是：

```text
List[GraspCandidate]
```

其中每个抓取包含：

```text
translation      相机系抓取中心
rotation_matrix  相机系抓取姿态
width            夹爪宽度
score            抓取评分
```

### 7. 可选目标过滤：`TargetMaskSelector`

位置：

```text
robot_grasp.py:419
```

只有传了 `--target-text` 才会用。

例如：

```bash
bash launch_grasp.sh --dry-run --target-text "banana"
```

它做：

```text
GroundingDINO 根据文本找目标框
SAM 根据目标框分割 mask
filter_grasps_by_mask() 保留投影落在 mask 里的抓取候选
save_target_mask_overlay() 保存 target_mask 图
```

如果你当前没有调 VLA/VLM，不用先读这部分。

### 8. 坐标变换：`CoordTransformer`

位置：

```text
robot_grasp.py:655
```

这是目前你调试最多的部分。

它的核心公式：

```text
T_base_cam = T_base_ee @ T_ee_cam
T_grasp_base = T_base_cam @ T_grasp_cam
```

其中：

```text
T_base_ee
  从 TF 查询 fr3_link0 -> fr3_hand_tcp

T_ee_cam
  从 camera.yaml 读取

T_grasp_cam
  AnyGrasp 输出的相机系抓取姿态
```

变换后会做两层过滤：

```text
workspace_base
  抓取点必须在机器人基座系工作空间内

max_approach_tilt_deg
  接近方向倾角不能超过阈值
```

你之前看到的日志：

```text
所有抓取均在工作空间外
变换后范围: X[...] Y[...] Z[...]
```

就是这个类打印的。

如果 Z 全负，优先怀疑：

```text
T_ee_cam 不对
use_inverse 方向不对
相机安装和标定不一致
ee_frame 与标定帧不一致
```

### 9. RViz 和调试图

相关函数：

```text
save_grasp_overlay_image()  robot_grasp.py:1570
publish_grasp_markers()    robot_grasp.py:1647
publish_best_grasp_3d()    robot_grasp.py:1724
```

作用：

```text
save_grasp_overlay_image()
  把相机系抓取投影到 RGB 图上，保存 jpg

publish_grasp_markers()
  发布多个候选抓取到 /anygrasp/grasp_markers

publish_best_grasp_3d()
  发布最佳抓取三轴和简化夹爪到 /anygrasp/best_grasp_3d
```

debug 图保存位置：

```text
/home/data/pnz/real_robot/debug_vis/<timestamp>/
```

### 10. 机械臂执行：`ArmController`

位置：

```text
robot_grasp.py:946
```

只有非 dry-run 时才会创建。

作用：

```text
连接 MoveIt /move_action
连接 /compute_cartesian_path
连接 /execute_trajectory
连接 Franka gripper action
执行完整抓取序列
```

最重要方法：

```text
move_joints()
  关节空间移动，比如回 Home

move_pose()
  MoveIt 位姿规划

_cartesian_move()
  笛卡尔直线接近

open_gripper()
close_gripper()
  夹爪开合

execute_grasp()
  开夹 -> 预抓取 -> 接近 -> 闭夹 -> 提升
```

`execute_grasp()` 的输入是：

```text
grasp_matrix
  基座系下的 TCP 抓取位姿
```

它会把 TCP 位姿转换成 MoveIt 实际控制的 `ee_frame` 位姿：

```text
T_base_link8 = T_base_tcp @ inv(T_ee_tcp)
```

这就是为什么 `tcp_frame`、`ee_frame`、URDF 末端几何很重要。

## 主流程变量图

建议你读 `GraspRobotNode.run()` 时，把变量按下面链路标出来：

```text
frame
  来自 CameraSubscriber.get_frame()

points, colors
  来自 depth_to_pointcloud(frame)

grasps_cam
  来自 AnyGraspClient.get_grasps(points, colors, lims)

grasps_base
  来自 CoordTransformer.transform(grasps_cam)

best
  grasps_base[0]

execute_grasp(best.grasp_matrix)
  非 dry-run 时执行
```

## dry-run 和真抓的区别

dry-run：

```text
bash launch_grasp.sh --dry-run
```

特点：

```text
不会创建 ArmController
不会调用 MoveIt 执行机械臂
会完成相机、AnyGrasp、坐标变换、debug 图和 RViz marker
```

真抓：

```text
bash launch_grasp.sh
```

特点：

```text
会先回 Home
会等待人工确认
会调用 ArmController.execute_grasp()
会真的移动机械臂和夹爪
```

自动真抓：

```text
bash launch_grasp.sh --no-confirm
```

特点：

```text
不询问，直接执行最优抓取
不建议早期调试使用
```

## 阅读时先不要看的部分

这些部分先跳过，等主流程懂了再回头看：

```text
quaternion_to_matrix()
matrix_to_quaternion()
_dispose_tf_listener_pair()
TF listener 重建细节
TargetMaskSelector 的 GroundingDINO/SAM 细节
OpenCV 画图细节
MoveIt 请求字段的每个参数
```

## 最小理解目标

读完这份指南后，你应该能回答：

```text
终端 4 为什么需要终端 2？
  因为要订阅 RealSense RGB-D。

终端 4 为什么需要终端 3？
  因为 AnyGrasp 推理在 ZMQ server 里。

终端 4 为什么需要终端 1？
  dry-run 需要 TF；真抓还需要 MoveIt 和 Franka 控制器。

抓取为什么会“工作空间外”？
  因为相机系抓取经过 T_base_ee @ T_ee_cam 转换后，不在 workspace_base 范围。

为什么 dry-run 不动机械臂？
  因为 dry-run 不创建 ArmController，也不调用 execute_grasp()。
```

一句话总结：

```text
robot_grasp.py 的主线就是：
相机取图 -> 点云 -> AnyGrasp -> 手眼/TF -> 过滤/可视化 -> MoveIt 执行。
```

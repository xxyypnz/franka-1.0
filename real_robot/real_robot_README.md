# AnyGrasp 真机抓取控制

将机械臂摆到合适视角后，一键运行 AnyGrasp 推理并自动执行抓取。

## 文件结构

```
real_robot/
├── anygrasp_server.py   # AnyGrasp ZMQ 推理服务（anygrasp11 环境）
├── robot_grasp.py       # ROS2 主控节点（相机/TF2/MoveIt2/交互确认）
├── config/
│   └── camera.yaml      # 相机话题、手眼标定 T_ee_cam、工作空间、机器人参数
├── colcon_ws/           # 自定义 MoveIt 启动包（法兰板 xyz_ee，默认 5.5 mm）
│   └── src/anygrasp_fr3_moveit/
├── launch_server.sh     # 启动推理服务
└── launch_grasp.sh      # 启动主控节点
```

## 架构

```
终端1: MoveIt2 + Franka 驱动
终端2: RealSense 相机节点
终端3: anygrasp_server.py  ←─ ZMQ REP :5560 ─→  终端4: robot_grasp.py
```

`robot_grasp.py` 订阅相机话题，生成点云，通过 ZMQ 发送给 `anygrasp_server.py`；
收到抓取候选后，通过 TF2 + 手眼标定矩阵将相机系坐标转换到机器人基座系，
用户确认后由 MoveIt2 执行完整抓取序列。

---

## 前置准备（仅首次）

### 1. 复制 AnyGrasp .so 库

```bash
cd /home/data/xzl/anygrasp_sdk/grasp_detection

# 查看可用版本（以 Python 版本号确定文件名）
ls gsnet_versions/
# 示例：Python 3.10
cp gsnet_versions/gsnet.cpython-310-x86_64-linux-gnu.so gsnet.so
cp ../license_registration/lib_cxx_versions/lib_cxx.cpython-310-x86_64-linux-gnu.so lib_cxx.so
```

### 2. 验证 License

```bash
cd /home/data/xzl/anygrasp_sdk/license_registration
./license_checker -c ../grasp_detection/license/licenseCfg.json
```

### 3. 安装 anygrasp11 环境中的 zmq（如果没有）

```bash
conda activate anygrasp11
pip install pyzmq
```

### 4. 编译自定义 MoveIt 启动包（带 5.5 mm 法兰板 xacro 偏移）

在 `fr3_link8` 与官方手模型之间通过 xacro 参数 `xyz_ee` 加入 **5.5 mm**（`ee_flange_z` 默认 `0.0055` m）。**改厚度**时可在 launch 里传 `ee_flange_z:=0.0056` 等，或改 `launch/moveit_user_flange.launch.py` 中的默认值。

```bash
source /opt/ros/humble/setup.bash
cd /home/data/xzl/anygrasp_sdk/real_robot/colcon_ws
colcon build --packages-select anygrasp_fr3_moveit --symlink-install
```

---

## 启动步骤

> 每次使用前，需要按顺序在 **4 个独立终端** 中分别执行。

### 终端 1：启动 MoveIt2 + Franka 驱动

**终端 1 里只能启动一个 MoveIt 栈**（不要同时开下面两条命令，会冲突）。  
**5.5 mm 法兰偏移只在使用自定义 launch 时生效**：官方 `franka_fr3_moveit_config` 的 `moveit.launch.py` **不会**传 `xyz_ee`，手仍按「贴在 `fr3_link8` 上」建模。  
**手眼标定与抓取执行必须使用同一套 MoveIt / URDF**。如果你重新做手眼标定，请也使用这里这套带 5.5 mm 法兰偏移的自定义 launch。  
**当前推荐的整条链语义为 `fr3_hand_tcp -> camera`**，所以标定输出和 `config/camera.yaml` 中的 `T_ee_cam` 都应理解为 `T_fr3_hand_tcp_cam`。

---

**A. 有 5.5 mm 用户法兰（默认用这条）** — `xacro` 里 `xyz_ee` 默认 `0 0 0.0055`：
/anygrasp/best_grasp_3d
/tomato_grasp/target
```bash
source /opt/ros/humble/setup.bash
source /home/data/xzl/anygrasp_sdk/real_robot/colcon_ws/install/setup.bash
# 若你还有自编译 Franka overlay，可在此之后继续 source 该 workspace
ros2 launch anygrasp_fr3_moveit moveit_user_flange.launch.py robot_ip:=172.16.0.2
```

- 厚度可调：`ee_flange_z:=0.0056` 等；轴向不对可试 `ee_flange_z:=-0.0055` 或改 `ee_flange_x` / `ee_flange_y`。
- 与官方 demo 一样会起一个 RViz；两条命令**不是**「先官方再自定义」叠加关系。

---

**B. 无额外法兰、要与官方 URDF 完全一致** — **没有** 5.5 mm 偏移：

```bash
source /opt/ros/humble/setup.bash
# 按需 source 你的 Franka overlay
ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=172.16.0.2
```

等待出现 `You can start planning now!` 后进行下一步。

### 终端 2：启动 RealSense 相机

```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

验证：
```bash
ros2 topic hz /camera/camera/color/image_raw   # 应约 30 Hz
ros2 topic hz /camera/camera/depth/image_rect_raw
```

### 终端 3：启动 AnyGrasp 推理服务

```bash
cd /home/data/xzl/anygrasp_sdk/real_robot
bash launch_server.sh
```

等待看到：
```
[Server] 模型加载完成 (X.Xs)
[Server] AnyGrasp 服务已就绪，监听 tcp://*:5560
```

### 终端 4：启动主控节点

```bash
cd /home/data/xzl/anygrasp_sdk/real_robot
```

**将机械臂摆到合适的观察视角**，然后运行：

```bash
conda deactivate
# 推荐先用 dry-run 模式验证（只推理不动臂）
bash launch_grasp.sh --dry-run --target-text "banana"

# 确认结果正常后，改用交互式执行（会要求输入 y 确认）
bash launch_grasp.sh --target-text "banana"

# 或直接自动执行最优抓取（3 秒倒计时后执行）
bash launch_grasp.sh --no-confirm --target-text "banana"
```

---

## 执行流程说明

```
Step 1: 检查 AnyGrasp 服务（ZMQ 连通性）
Step 2: 订阅相机话题，获取一帧同步 RGBD 图像
Step 3: 相机内参 → 深度图反投影 → 点云 (N,3)
        点云通过 ZMQ 发送给 anygrasp_server.py
        返回按 score 排序的抓取候选
Step 4: TF2 查询 fr3_link0 → fr3_hand_tcp 得到 T_base_ee
        T_base_cam = T_base_ee @ T_ee_cam  (T_ee_cam 从 config/camera.yaml 读取，语义为 T_fr3_hand_tcp_cam)
        T_grasp_base = T_base_cam @ T_grasp_cam
        按 workspace_base 过滤，打印 Top-5 结果
Step 5: 发布 /anygrasp/grasp_markers 到 RViz 可视化
        （可选）等待用户输入 y/N 确认
        MoveIt2 执行抓取序列：
          1. 开夹 (0.08 m)
          2. 移到预抓取位置 (沿接近轴后退 10 cm)
          3. 缓慢接近目标 (速度缩放 2%)
          4. 闭夹 (force=30 N)
          5. 提升 15 cm
```

---

## RViz 可视化

在 RViz 中添加以下显示：

| 类型 | Topic | 说明 |
|------|-------|------|
| MarkerArray | `/anygrasp/grasp_markers` | 抓取点（球体）+ 接近方向（箭头） |
| PoseStamped | `/anygrasp/best_grasp_3d` | 最优抓取姿态轴 |

Fixed Frame 设为 `fr3_link0`。
/anygrasp/best_grasp_3d
---

## 常见问题排查

### 问题：AnyGrasp 服务不可达
- 确认终端3中服务已启动，看到 `服务已就绪` 字样
- 防火墙检查：`telnet localhost 5560`

### 问题：无法获取 RGBD 图像
- 确认 RealSense 已启动：`ros2 topic list | grep camera`
- 确认话题名与 `config/camera.yaml` 中一致（不同 SDK 版本话题名可能不同）

### 问题：AnyGrasp 未返回任何抓取
- 适当放宽 `workspace_cam`（在 `config/camera.yaml` 中修改 `grasp.workspace_cam`）
- 确认场景中有可抓取物体，相机距离物体 0.3~0.8 m

### 问题：所有抓取均在工作空间外
- 检查 `config/camera.yaml` 中的 `hand_eye_calibration.T_ee_cam` 是否为最新标定结果
- 检查 `workspace_base` 范围是否合适
- 运行 `--dry-run` 查看日志中打印的变换后坐标范围

### 问题：MoveGroup goal 被拒绝 / 规划失败
- 确认机械臂处于非错误状态（Franka 指示灯白色）
- 目标位置可能在 MoveIt2 工作空间外或存在碰撞
- 尝试调整 `workspace_base` 以排除不合理位置

---

## 配置调整

编辑 `config/camera.yaml` 中的关键参数：

```yaml
grasp:
  workspace_cam: [-0.40, 0.40, -0.40, 0.40, 0.05, 1.20]  # 相机系过滤范围
  pre_grasp_offset: 0.10   # 预抓取退后距离（米），太小会碰撞
  lift_height: 0.15        # 抓取后提升高度（米）
  grasp_force: 30.0        # 夹持力（N），根据物体调整

workspace_base:
  z_min: 0.00   # 太低容易碰桌面，按实际情况调整

robot:
  velocity_scaling: 0.05   # 速度缩放（5%），确认安全后可适当提高
```

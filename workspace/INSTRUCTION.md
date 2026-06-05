# pnz 目录结构与文件用途说明

本文档基于当前 `/home/data/pnz` 目录整理。这个目录本质上是一个 AnyGrasp SDK 加真机 Franka/FR3 抓取集成工程，主要能力是：

1. 用 AnyGrasp 从 RGB-D/点云中预测抓取候选。
2. 用 ZMQ 把 AnyGrasp 推理服务和 ROS2 真机控制节点隔离到不同 Python 环境。
3. 用 RealSense 提供 RGB-D，用手眼标定把相机系抓取转换到 `fr3_link0` 基座系。
4. 用 MoveIt2 和 Franka ROS2 驱动执行开夹、预抓取、接近、闭夹、抬升。

当前仓库内没有发现名为 `PI0.5`、`pi0.5` 或 `pi_0.5` 的模型代码；现有可直接运行的主线是 AnyGrasp 真机抓取链路。

## 顶层结构

```text
/home/data/pnz
├── README.md
├── DEPLOY_GUIDE.md
├── requirements.txt
├── cuda-repo-ubuntu2204-11-8-local_11.8.0-520.61.05-1_amd64.deb
├── grasp_detection/
├── grasp_tracking/
├── real_robot/
├── license_registration/
├── pointnet2/
├── dependencies/
├── .vscode/
├── .gitignore
└── workspace/
```

## 顶层文件

`README.md`
: AnyGrasp SDK 官方风格说明。包含项目背景、论文链接、系统要求、MinkowskiEngine/PointNet2 安装方法、许可证申请入口、检测/跟踪 demo 指引。它是理解 SDK 原始能力的第一份文档。

`DEPLOY_GUIDE.md`
: 已有中文部署指南，覆盖环境、许可证、模型权重、输入格式、推理、坐标转换、真实机器人接入和常见问题。注意：该文件开头包含账号、订阅链接、激活卡密等敏感信息，不建议继续传播；新文档引用其技术内容，不复写敏感内容。

`requirements.txt`
: Python pip 依赖清单：`numpy`、`Pillow`、`scipy`、`tqdm`、`graspnetAPI`、`open3d`。这是 AnyGrasp demo 的基础依赖，不包含 PyTorch、CUDA、ROS2、Franka、MoveIt2、pyzmq 等系统/运行时依赖。

`cuda-repo-ubuntu2204-11-8-local_11.8.0-520.61.05-1_amd64.deb`
: Ubuntu 22.04 的 CUDA 11.8 本地安装包。用于离线或固定版本安装 CUDA。是否使用取决于机器已有 CUDA/PyTorch 版本。

`.gitignore`
: 忽略 `__pycache__`、`*.egg-info`、`*.so`、`.TimeRecord`、`license` 等构建产物/授权文件。当前工作区里仍然存在一些被忽略的二进制和 license 文件，说明这份目录是可运行工作副本，不是纯源码包。

`.vscode/settings.json`
: VS Code 设置，只声明 ROS 发行版为 `humble`。

`workspace/`
: 本次新增的工作说明目录，放置 `INSTRUCTION.md` 和 `GUIDE.md`。后续实验记录、配置快照也建议放在这里或另建 `workspace/runs/`。

## grasp_detection：AnyGrasp 抓取检测

```text
grasp_detection/
├── README.md
├── demo.py
├── demo.sh
├── run_anygrasp.sh
├── checkpoint_detection.tar
├── log/checkpoint_detection.tar
├── example_data/
│   ├── color.png
│   └── depth.png
├── gsnet.so
├── lib_cxx.so
├── gsnet_versions/
├── license/
└── license_ZilongXie.zip
```

`README.md`
: 检测 demo 的最小说明：需要把对应 Python 版本的 `gsnet.*.so` 和 `lib_cxx.*.so` 复制为 `gsnet.so`、`lib_cxx.so`，把 license 目录放在本目录，并把模型权重放到 `log/`。

`demo.py`
: 离线检测主程序。读取 `example_data/color.png` 和 `example_data/depth.png`，硬编码相机内参和 `lims`，将深度图反投影为点云，调用 `AnyGrasp.get_grasp(points, colors, lims=...)`，再做 NMS、按分数排序并输出前 20 个抓取。加 `--debug` 会用 Open3D 显示点云和夹爪。

`demo.sh`
: 简单启动脚本：`python demo.py --checkpoint_path log/checkpoint_detection.tar --top_down_grasp`。

`run_anygrasp.sh`
: 本地旧路径启动脚本，路径仍写死为 `/home/data/xzl/anygrasp_sdk/grasp_detection` 和 `/home/xzl/anaconda3/envs/anygrasp11/bin/python`。在当前 `/home/data/pnz` 下直接使用前应改路径，或者优先用 `real_robot/launch_server.sh` 和手动命令。

`checkpoint_detection.tar`
和 `log/checkpoint_detection.tar`
: AnyGrasp 抓取检测模型权重。`demo.py` 通常使用 `log/checkpoint_detection.tar`。

`example_data/color.png`、`example_data/depth.png`
: 离线 demo 的 RGB-D 示例输入。深度图按毫米处理，`demo.py` 中 `scale=1000.0`。

`gsnet.so`
: 当前目录中实际被 `from gsnet import AnyGrasp` 加载的检测 SDK 二进制。应与运行 Python 版本匹配。

`lib_cxx.so`
: AnyGrasp 授权/底层 C++ 依赖库的当前加载版本。也必须与 Python 版本匹配。

`gsnet_versions/`
: 多 Python 版本的 `gsnet` 二进制库，包括 3.6、3.7、3.8、3.9、3.10、3.11、3.12、3.13。使用哪个版本取决于 `python --version`，例如 Python 3.10 使用 `gsnet.cpython-310-x86_64-linux-gnu.so`。

`license/`
: 当前机器授权文件目录，包含 `.lic`、`.public_key`、`.signature`、`licenseCfg.json`。这是敏感文件，不应提交或外发。

`license_ZilongXie.zip`
: 授权压缩包，同样是敏感文件。

`.TimeRecord`
: SDK/授权运行留下的时间记录文件，不是源码。

## grasp_tracking：AnyGrasp 抓取跟踪

```text
grasp_tracking/
├── README.md
├── demo.py
├── demo.sh
├── example_data/
├── tracker_versions/
├── license/
└── license_ZilongXie.zip
```

`README.md`
: 跟踪 demo 说明。运行前需要 `tracker.so`、`lib_cxx.so`、license 和跟踪权重。

`demo.py`
: 离线抓取跟踪 demo。逐帧读取 `example_data/color_000.png` 到 `color_029.png` 以及对应 `depth_000.npy` 到 `depth_029.npy`，构建点云，调用 `AnyGraspTracker.update(points, colors, grasp_ids)`。第一帧按空间范围选一些候选作为跟踪目标，后续帧持续更新抓取 ID。`--debug` 会用 Open3D 播放点云和夹爪。

`demo.sh`
: 简单启动脚本：`python demo.py --checkpoint_path log/checkpoint_tracking.tar --filter oneeuro`。当前文件清单没有看到 `log/checkpoint_tracking.tar`，所以跟踪 demo 可能需要额外放置权重。

`example_data/`
: 30 帧 RGB-D 序列。彩色为 PNG，深度为 NPY。用于验证抓取跟踪随时间的稳定性。

`tracker_versions/`
: 多 Python 版本的跟踪 SDK 二进制库，包括 3.6 到 3.13。实际运行时需要把匹配版本复制为 `tracker.so`。

`license/`、`license_ZilongXie.zip`
: 跟踪 SDK 授权文件和压缩包，敏感。

## real_robot：真实 Franka/FR3 抓取集成

```text
real_robot/
├── real_robot_README.md
├── anygrasp_server.py
├── robot_grasp.py
├── launch_server.sh
├── launch_grasp.sh
├── config/
│   ├── camera.yaml
│   └── safety.yaml
├── tools/
│   └── diagnose_tf_vs_current_pose.py
├── colcon_ws/
└── debug_vis/
```

`real_robot_README.md`
: 真机抓取说明文档。描述 4 终端架构：MoveIt2/Franka、RealSense、AnyGrasp ZMQ 服务、ROS2 主控节点。里面的路径仍是旧的 `/home/data/xzl/anygrasp_sdk`，在当前目录下执行时应替换为 `/home/data/pnz`。

`anygrasp_server.py`
: AnyGrasp ZMQ 推理服务。它会把 `../grasp_detection` 插入 `sys.path`，并 `chdir` 到 `grasp_detection`，这样 `gsnet.so` 能找到 `license/` 和 `lib_cxx.so`。服务使用 REP socket 监听 `tcp://*:5560`，请求字段是点云 `points`、颜色 `colors` 和相机系工作空间 `lims`，响应字段是按分数排序的抓取候选。

`robot_grasp.py`
: 真机主控 ROS2 节点，核心文件。主要模块包括：

- 配置加载：读取 `config/camera.yaml` 和 `config/safety.yaml`。
- 相机订阅：订阅 RealSense 彩色、深度、CameraInfo 话题。
- 点云生成：用深度内参反投影，输出相机系 `(N,3)` 点云和颜色。
- ZMQ 客户端：连接 `localhost:5560`，调用 AnyGrasp 推理服务。
- 可选目标过滤：如果传 `--target-text`，会尝试使用外部 `vlm_nbv` 中的 GroundingDINO + SAM 对目标做 mask，再保留落在 mask 内的抓取。
- 坐标变换：用 `T_base_cam = T_base_ee @ T_ee_cam` 把相机系抓取变成基座系抓取。
- 过滤：按 `workspace_base` 和接近方向倾角过滤候选。
- 可视化：发布 `/anygrasp/grasp_markers`、`/anygrasp/best_grasp_pose`、`/anygrasp/best_grasp_3d`，并保存 `debug_vis/<timestamp>/grasp_overlay_*.jpg`。
- MoveIt2 执行：开夹、移动到预抓取、笛卡尔直线接近、闭夹、提升。

`launch_server.sh`
: 启动 AnyGrasp 推理服务的脚本。默认使用 `anygrasp11` 环境，Python 路径写死为 `/home/xzl/anaconda3/envs/anygrasp11/bin/python`。如果当前机器 conda 安装位置不同，需要修改 `PYTHON_BIN`。会设置 `PYTHONNOUSERSITE=1` 和 `OMP_NUM_THREADS=8`。

`launch_grasp.sh`
: 启动真机主控节点的脚本。会 source `/opt/ros/humble/setup.bash`，然后执行 `python3 robot_grasp.py "$@"`。它还保留了外部 `vlm_nbv` 的旧路径 `/home/data/xzl/vlm_nbv`；不用目标文本过滤时可以忽略，用 `--target-text` 时需要保证这个路径和依赖真实存在，或用 `--vlm-nbv-root` 指定新路径。

`config/camera.yaml`
: 真机抓取的关键配置文件。内容包括：

- RealSense 话题名。
- 深度缩放、最小/最大深度。
- 手眼标定 `T_ee_cam`，当前语义建议是 `T_fr3_hand_tcp_cam`。
- AnyGrasp 相机系工作空间 `workspace_cam`。
- ZMQ 端口和超时。
- 抓取数量 `top_k`、接近角过滤、预抓取距离、提升高度、夹持力。
- 基座系工作空间 `workspace_base`。
- 机器人 IP、base frame、ee frame、MoveIt group、速度、TCP frame、Home 关节角、是否使用 current_pose 覆盖 TF。

`config/safety.yaml`
: 安全限速配置。当前把普通运动速度/加速度缩放上限和接近阶段速度上限都限制在 `0.04`。实际速度取 `camera.yaml` 与 `safety.yaml` 中更小的值。

`tools/diagnose_tf_vs_current_pose.py`
: TF 诊断工具。对比 TF 中 `base_frame -> ee_frame` 与 `/franka_robot_state_broadcaster/current_pose` 的平移和旋转差异。如果差异达到厘米级或角度明显，说明手眼链路不应使用 `current_pose` 覆盖 TF，应保持 `use_current_pose_for_hand_eye_transform: false`。

`debug_vis/`
: 真机/干跑留下的可视化结果。每次运行通常生成时间戳目录，里面有：

- `grasp_overlay_<timestamp>.jpg`：把相机系抓取中心和最佳抓取接近方向投影到 RGB 图。
- `target_mask_<timestamp>.jpg`：如果启用 `--target-text`，保存目标检测/分割 mask 叠加图。
- `bug.txt`：人工记录的调试信息。

### real_robot/colcon_ws

```text
real_robot/colcon_ws/
├── src/anygrasp_fr3_moveit/
├── install/
├── build/
└── log/
```

`src/anygrasp_fr3_moveit/`
: 自定义 ROS2 Python 包，作用是提供一个带用户法兰偏移的 FR3 MoveIt launch。

`src/anygrasp_fr3_moveit/launch/moveit_user_flange.launch.py`
: 从 `franka_fr3_moveit_config` 的 MoveIt launch 派生，给 `fr3.urdf.xacro` 传入 `xyz_ee`。默认 `ee_flange_z=0.0055` 米，用于补偿 5.5 mm 用户法兰板。它会启动 RViz、robot_state_publisher、move_group、ros2_control、joint_state_publisher、franka state broadcaster、gripper launch 和控制器 spawner。

`src/anygrasp_fr3_moveit/package.xml`
: ROS2 包依赖声明，包括 `franka_description`、`franka_fr3_moveit_config`、`franka_gripper`、`moveit_ros_move_group`、`ros2_control`、`rviz2`、`xacro` 等。

`src/anygrasp_fr3_moveit/setup.py`、`setup.cfg`、`resource/`、`anygrasp_fr3_moveit/__init__.py`
: 标准 `ament_python` 包结构。

`install/`、`build/`、`log/`
: colcon 构建产物、安装空间和历史构建日志。不是主要源码，但可用 `install/setup.bash` 启用自定义 launch。

## license_registration：许可证申请与检查

```text
license_registration/
├── README.md
├── license_checker
├── lib_cxx_versions/
└── sample_license/
```

`README.md`
: 许可证流程说明：运行 `./license_checker -f` 获取机器特征码，提交表单申请 license，收到 zip 后用 `./license_checker -c license/licenseCfg.json` 检查授权状态，并把 license 目录放到 `grasp_detection/` 和 `grasp_tracking/`。

`license_checker`
: 授权检查二进制。常见问题是 Ubuntu 22.04 缺 `libcrypto.so.1.1`，需要安装兼容 OpenSSL 1.1。

`lib_cxx_versions/`
: 多 Python 版本的 `lib_cxx` 二进制。运行检测或跟踪时要把匹配版本复制到对应目录并命名为 `lib_cxx.so`。

`sample_license/`
: 示例 license 目录结构，包含 `licenseCfg.json`、`.lic`、`.public_key`、`.signature`。这是格式参考，不一定能授权当前机器。

## pointnet2：PointNet++ CUDA 扩展

```text
pointnet2/
├── setup.py
├── pointnet2/
│   ├── __init__.py
│   ├── pointnet2_modules.py
│   ├── pointnet2_utils.py
│   ├── pytorch_utils.py
│   └── _ext_src/
├── build/
├── dist/
└── pointnet2.egg-info/
```

`setup.py`
: 用 `torch.utils.cpp_extension.CUDAExtension` 编译 `pointnet2._ext`。源文件来自 `_ext_src/src/*.cpp` 和 `_ext_src/src/*.cu`，头文件来自 `_ext_src/include/`。

`pointnet2/pointnet2_modules.py`
: PointNet++ set abstraction / feature propagation 等网络模块封装。

`pointnet2/pointnet2_utils.py`
: Python 层调用 CUDA 扩展的工具函数，例如采样、分组、插值、ball query/cylinder query 等。

`pointnet2/pytorch_utils.py`
: PyTorch 通用层和工具函数。

`pointnet2/_ext_src/include/`
: CUDA/C++ 扩展头文件，如 `ball_query.h`、`sampling.h`、`group_points.h`、`interpolate.h`、`cylinder_query.h`、`cuda_utils.h`。

`pointnet2/_ext_src/src/`
: CUDA/C++ 扩展实现，如 `ball_query_gpu.cu`、`sampling_gpu.cu`、`group_points_gpu.cu`、`interpolate_gpu.cu` 以及 pybind 绑定。

`build/`、`dist/`、`pointnet2.egg-info/`
: 编译和安装产物。

## dependencies/MinkowskiEngine：稀疏卷积依赖

```text
dependencies/MinkowskiEngine/
├── README.md
├── setup.py
├── requirements.txt
├── MinkowskiEngine/
├── src/
├── pybind/
├── examples/
├── docs/
├── tests/
├── docker/
├── build/
├── dist/
└── MinkowskiEngine.egg-info/
```

这是 AnyGrasp 依赖的定制 MinkowskiEngine。通常不需要读完所有源码；部署时需要确认它已经按当前 Python、PyTorch、CUDA 编译安装成功。

`setup.py`
: MinkowskiEngine 编译入口。

`MinkowskiEngine/`
: Python API 层，包含稀疏张量、卷积、池化、归一化、插值、剪枝、坐标管理等模块。

`src/`
: C++/CUDA 后端源码，包含坐标哈希、kernel map、稀疏卷积、转置卷积、池化、broadcast、pruning、interpolation、SPMM 等实现。

`pybind/`
: Python/C++/CUDA 绑定入口。

`examples/`
: 官方示例，如 ModelNet40 分类、UNet、MinkUNet、重建、VAE、多 GPU 示例等。

`docs/`
: MinkowskiEngine 文档源文件和图片。

`tests/`
: Python 和 C++/CUDA 测试。

`docker/`
: Dockerfile。

`build/`、`dist/`、`MinkowskiEngine.egg-info/`
: 构建和安装产物。

## 推荐阅读顺序

1. 先读 `README.md`，搞清 AnyGrasp SDK 原始安装和授权要求。
2. 再读 `grasp_detection/demo.py`，理解 RGB-D 到点云再到抓取候选的最小闭环。
3. 然后读 `real_robot/anygrasp_server.py`，理解为什么推理服务单独跑在 `anygrasp11` 环境。
4. 接着读 `real_robot/config/camera.yaml`，明确相机话题、手眼标定、工作空间、机器人 frame 的语义。
5. 再读 `real_robot/robot_grasp.py` 的主流程 `GraspRobotNode.run()`，从服务检查、取图、点云、推理、坐标变换、可视化到执行。
6. 最后读 `real_robot/colcon_ws/src/anygrasp_fr3_moveit/launch/moveit_user_flange.launch.py`，确认 MoveIt/URDF 与手眼标定使用同一套末端几何。

## 哪些内容不要优先改

- `dependencies/MinkowskiEngine/` 和 `pointnet2/_ext_src/` 是底层依赖，除非编译失败或 CUDA/PyTorch 不匹配，不应先改。
- `grasp_detection/gsnet.so`、`grasp_tracking/tracker_versions/*.so`、`license_registration/lib_cxx_versions/*.so` 是闭源二进制，不能从源码调试。
- `real_robot/colcon_ws/build`、`install`、`log` 是构建产物，重新 `colcon build` 时可再生成。
- `license/` 和 `license_ZilongXie.zip` 是授权敏感文件，应本地保存，不要放入共享文档或 Git。

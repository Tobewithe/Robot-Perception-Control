# 路线图：RGB-D 视觉引导机械臂抓取闭环

## 目标和范围
第一版任务：固定桌面场景，单个颜色/类别明确物体，抓取后放到指定区域；继而多物体、遮挡、失败恢复。先仿真验证，再争取授权的真实机械臂和 RGB-D 相机。MVP 不依赖 VLA、自然语言、复杂学习抓取或其他仓库的模型。不要购买设备或默认能够使用学校设备。

## P0：资源、环境和 ROS 基础
- 只读确认操作系统（Windows 可采用合适 Linux 环境；记录 WSL/虚拟机 GPU、GUI、网络/USB限制）、CPU/GPU、磁盘和授权硬件。默认稳定候选 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2；按实际驱动官方兼容矩阵选择。不要自动改系统或安装驱动。
- 建立 colcon 工作空间和最小 rclcpp 节点，练 Topic、Service、Action、参数、QoS、日志、TF2；用 rviz2 查看坐标系与机器人。固定版本并记录构建/启动命令。
- 选一款有成熟 URDF、MoveIt config、模拟控制器的官方教学机械臂（例如 Panda 官方教程模型；以实际可安装和许可为准）。先通过官方 RViz/MoveIt demo 的规划与 mock 执行，再使用 Gazebo 物理仿真。
- **门禁**：colcon build/test、节点通讯、TF 树、一次 mock 规划执行均真实通过，记录终端输出。RViz/mock 不是 Gazebo 物理抓取，更不是真机。

## 计划架构（按需求逐步增加包）
```text
ros2_ws/src/
  robot_description/     # URDF/SRDF、现有模型配置与启动
  robot_bringup/         # launch、mode=mock/sim/real、默认禁止 real
  robot_perception/      # RGB-D、检测、三维几何、时间与置信度
  robot_task/            # 状态机、MoveIt 接口、执行/结果校验
  robot_interfaces/      # 仅标准消息不够时才新增接口
  robot_sim/             # 桌面、物体、传感器与场景配置
tests/ / scripts/        # 回放、场景 seeds、指标、故障注入
experiments/<run_id>/    # 场景、rosbag/日志清单、评测报告
docs/STATUS.md / docs/learning/
```
先用标准 sensor_msgs/Image、CameraInfo、PointCloud2，geometry_msgs/PoseStamped、tf2、MoveIt Action 等；必要时新增含 object_id、confidence、frame_id、timestamp、calibration_id 的感知结果。接口实现前先确定单位、坐标、时间和错误语义。适配器仅在真正需要模拟和真实后端互换时引入。

## P1：几何感知与标定
- 使用可用 RGB-D 仿真相机或合法离线数据：颜色阈值/简单分割作为基线；计算目标像素、有效深度、相机内参反投影、目标点云、质心/朝向。注意深度配准、尺度、无效值和坐标系。C++ Eigen/OpenCV + tf2 实现关键几何路径，保存可解释调试 overlay/点云。
- 通过固定内参与 TF 外参将相机坐标转至 base_link，先单测已知解析场景；独立使用模拟 ground truth 评测空间误差，禁止作为闭环输入。比较相机到基座的变换与真实设备标定概念（eye-in-hand/eye-to-hand）；后期有真机时使用标定板和多姿态采样，记录重投影误差、独立验证误差与不确定性，不能把仿真 TF 叫作真机手眼标定。
- 可选 ROS bag 回放，严格区分离线时钟和实时同步。记录位置误差（毫米）、角度误差（如任务可定义）、感知成功率/耗时、TF/深度失败比例。
- **门禁**：坐标/单位/反投影/TF 时间测试通过；至少多个固定与扰动场景的真实仿真或离线观测完成，输出可核查位置误差和失败案例。

## P2：规划、执行、抓取物理闭环（MVP）
- MoveIt 2 读取 PoseStamped；依据桌面高度、夹爪约束和安全余量计算预抓取/抓取/抬起/放置位姿；PlanningScene 包含桌面与障碍物。实现规划成功、碰撞、关节限制、执行超时等检查，不直接向驱动输出未经约束的轨迹。
- 状态机建议 IDLE → OBSERVE → VALIDATE → PLAN → EXECUTE → VERIFY → PLACE → COMPLETE；失败进入 FAILED/SAFE_STOP；仅在明确无在途执行、场景重新观测且安全条件满足时有限次重试。取消/超时/陈旧帧/TF 缺失必须显式处理；真实执行默认锁闭。
- 先 RViz/mock，再 Gazebo + ros2_control 真实仿真物理交互。不能用简单对象 attach 或场景 teleport 冒充物理抓取成功；若仅 attach，记录为规划仿真而非物理抓取。物理抓取用仿真接触/夹持或经说明的夹爪模型，并以物体最终位姿/保持时间验证。
- 固定场景种子，至少 30 次单物体试验作为初期目标，逐步加入多物体/随机位置/光照/遮挡/障碍。记录所有试验（含失败），指标：感知成功率、规划成功率、物理抓取/放置成功率、端到端成功率、循环时间 p50/p95、重试/失败原因、位置误差。目标例如单物体端到端 ≥80%、无已观察碰撞，但阈值需正式试验前按场景冻结；不等于安全认证。
- **门禁**：实际跑完冻结场景；用物理仿真反馈确认完成，不借 ground truth 作决策；故障注入（过期感知、无深度、TF 缺失、障碍物、规划失败、控制超时）验证不执行无效任务。保留日志、结果、视频/截图与复现命令。若仅 mock 则门禁未通过。

## P3：真实设备联调（条件门禁）
- 若可访问学校/企业设备，先取得明确设备和现场授权，核对厂商 SDK/ROS 驱动、控制器接口、相机支持、网络/串口、急停和安全规范。无授权时保持 BLOCKED，不影响仿真作品交付。
- 先只读设备状态和相机流 → 独立相机标定/手眼标定 → 有资质人员复核工作区与安全限制 → dry-run/单步低速空载 → 受控单物体实验。任何运动需要现场安全确认；不远程无人值守运行，不自动解除急停，不修改厂商保护。机器人上运行 AI 生成代码之前必须经过人工审查。
- 记录实机与仿真差异（深度噪声、时间同步、误差、夹爪接触、延迟和安全状态）；在批准范围内测真实误差/成功率/周期，报告样本数与失败。无真机证据禁止简历写“完成真实机械臂部署”。

## P4：能力扩展（MVP 后）
- 将颜色基线替换为已验证的 YOLO/其他分割模型，对比感知精度、时延和端到端成功率；相机、规划、控制接口不变。ONNX/TensorRT 只在有对应平台实测时做。
- 可接收结构化高层语义指令（VLM/LLM/Agent），但模型只提供目标/任务候选，所有几何、碰撞、安全和执行约束由确定性模块与厂商控制器验证。不能让语言模型直接输出底层控制命令。
- 资源允许再做 ACT/Diffusion Policy 或其他模仿学习、VLA 对照：独立遥操作/仿真数据、明确 action space 和频率、留出场景、成功率与传统模块化基线；无真机时明确为仿真实验。

## 交付材料
构建与启动命令、架构与 TF 图、C++ 核心模块、测试报告、仿真视频、端到端指标表、失败恢复演示、真实设备验收边界与面试说明。确保第一次 MVP 能独立演示，不需要 LLM/VLM 仓库运行。

## 参考
- Gazebo 与 ROS 配套：https://gazebosim.org/docs/harmonic/ros_installation/
- MoveIt 2：https://moveit.ai/install-moveit2/binary/
- ROS 2 Jazzy：https://docs.ros.org/en/jazzy/
- ros2_control：https://control.ros.org/jazzy/

# uav_patrol_ws 低空巡防

按《低空安全巡防挑战赛》V9 阅读稿的图 1 至图 4、表 2 和表 6 实现。默认模式由下视相机读取任务码，结合机载定位与点云绕开五根桁架，优先从西向东穿过两面墙的门洞，分别向指定图像靶、火焰靶、滑轨人员靶投放中继器、消防物资和急救包。识别指定圆内的 ArUco 后对准固定圆心降落，等待底座确认停桨。

[参数索引](config/README.md) · [视觉回放](docs/visual-replay.html) · [定点回放](docs/fixed-replay.html) · [验证记录](docs/validation.md) · [任务流程](docs/mission.md) · [识别参数](docs/perception.md) · [计分复核](docs/scoring.md)

## 在本机运行

Windows 入口 `F:\Projects\uav_patrol_ws` 是指向 Ubuntu-20.04 的目录符号链接，实际工作空间在 `/home/phoenixtech/uav_patrol_ws`。两处编辑的是同一份文件。请用 WSL 的 Linux 路径构建，避免经 `/mnt/f/Projects` 回访链接。

```powershell
wsl.exe -d Ubuntu-20.04 --cd /home/phoenixtech/uav_patrol_ws
```

## 从哪里改参数

直接编辑工作空间根目录的 [config](config/README.md)。保存后重新启动即可生效。每轮启动前都做离线校验，运行时使用日志目录中的 `flight.yaml`，同一轮内参数保持不变。

- 在 [mission.yaml](config/mission.yaml) 改搜索点、飞行高度、速度引导、避障和多帧确认。在 [perception.yaml](config/perception.yaml) 改模型与识别阈值。在 [runtime.yaml](config/runtime.yaml) 改话题、同步和超时。
- [field.yaml](config/field.yaml) 是实机与仿真共享的公开场地信息。仿真布局和模拟器设置单独管理。运行 `bash check_config.sh --sim` 或 `bash check_config.sh --sitl` 可先检查参数。
- 实机雷达、相机、舵机串口和控制器统一用 `uav_base_ws/config/vehicles/<机体名>`。巡防的 [servo.yaml](config/servo.yaml) 负责每一路的通道、角度、安装偏移和延时。[physical.yaml](config/physical.yaml) 负责选机体、任务保护包络、现场坐标、发令与标定状态。

## 起飞机头方向

机头按 H 起点指向任务二维码。当前场地为正北（+Y，90°）。视觉任务用 [field.yaml](config/field.yaml) 中的 `start` 和 `qr`，纯定点任务用 [fixed.yaml](config/fixed.yaml) 中的相对坐标 `qr.center`。移动二维码后重启即可，`bash check_config.sh --sitl` 会显示航向。Gazebo 中两只蓝色旋翼在机头侧，回放中可点击“起飞航向目标”查看起点。

两种任务在巡航时保持这条连线的方向。实机应在起飞前按此方向摆放，并按实际定位坐标系标定 `map_yaw`。纯定点末段仍释放航向控制，保持 OFFBOARD 垂降。

## 纯定点模式

打开 [config/fixed.yaml](config/fixed.yaml)，第一项为 `enabled: false` 时沿用原视觉任务。设为 `true` 后重启，实机和仿真都会切换到独立的[定点任务控制器](src/patrol_mission/src/patrol_mission/fixed.py)。坐标以起飞点为原点，东、北、上为正，单位为米。[参数说明](config/README.md#纯定点参数)列出了两侧门洞、任务码、五根柱子、五块投放板和南北降落标记的填写方式。

```bash
cd ~/uav_patrol_ws
bash check_config.sh --sitl
bash start_sim.sh --generate-only        # 查看日志目录中的 fixed_route.yaml 和 patrol.world
bash start_sim.sh --task 'port south'   # 只覆盖本次仿真的二维码内容
bash start_sim.sh --gui                 # 用配置中的二维码内容飞完整场
```

可先打开 [PX4 定点回放](docs/fixed-replay.html)，勾选“显示起飞前规划的航线”对照实际轨迹。任务在起飞前生成整条折返路线。飞到任务码、经过目标、对正降落码时输出对应信息。中继和消防投放完成后直接穿降落区门，到固定人员靶投急救包。每次先下降、稳住并确认投放口位置。最后在南北标记之一正上方转入 OFFBOARD 垂降，等待底座确认落地和锁桨。

**纯定点不启动巡防视觉或点云避障，也不追踪移动物体。** 扫码、标签和降落位置提示由航点触发，日志不生成识别图像或视觉成绩。实机仍需要底座提供定位、控制和舵机串口。重启前应核对实际场地、机体包络与全部航点。复原 `enabled: false` 可切回原流程。

## Gazebo 场地

WSL 中首次运行先执行 `bash build.sh`。本机已构建好，可直接选一条命令运行。图形模式需要 WSLg 或本地 X11 显示。

```bash
bash start_sim.sh --world-only           # 只看场地，关窗结束
bash start_sim.sh --gui --task 'port south'    # 带窗口自动跑一场
bash start_sim.sh --gui --keep-open      # 降落后保留窗口，关窗再生成回放
bash start_sim.sh --generate-only        # 只生成本次 world 和贴图
```

每次启动都从 [base.world](src/patrol_mission/worlds/base.world) 生成独立场地。视觉模式用 [simulation.yaml](config/simulation.yaml) 选择场景文件、任务码和种子。在 [field.yaml](config/field.yaml) 设置墙、起降点和轨道。修改 [objects.yaml](config/objects.yaml) 可移动立柱、静靶、标记板和人员靶。保持 `seed: 0`，保存后重启即可，无需重新编译。可查看[改坐标示例](docs/scene.md)和 [Gazebo 运行截图](docs/gazebo.png)。

## 任务与回放

默认视觉任务使用图 1 的近似布局和 `airport north`。任务码首词可选 `airport`、`port` 或 `parking`，次词为 `north` 或 `south`。非零种子打乱靶图类别并改变靶位、柱位和降落板偏置。参数只交给场景生成器。任务节点根据相机图像读码。

```bash
bash start_sim.sh --task 'parking south' --seed 3
bash start_sim.sh --sitl --task 'port north' --seed 4
```

每场在 `logs/sim_*` 新建独立目录。完整任务结束时终端显示复核结果和 `replay.html` 路径。在 Windows 中用浏览器打开即可拖动时间轴、调整播放倍速或点击事件。回放不依赖网络。中途停止及机载记录可用[日志复盘工具](docs/interfaces.md#机载记录复盘)查看轨迹、高度和感知延迟。
本次归档的六个任务码可以从回放页切换。页面底部可查看对应日志中留存的二维码、三个投放目标及 ArUco 原帧，并跳转到各帧的曝光时刻。


| 模式 | 运行内容 | 用途 |
| --- | --- | --- |
| `bash start_sim.sh` | 独立 ROS Master、真实 `uav_ctrl` 节点、运动学飞控替身、合成相机与点云 | 快速检查决策、消息和时序 |
| `bash start_sim.sh --gui` | PX4 SITL、Gazebo Classic 实体赛场、MAVROS、底座控制器 | 可视化自动飞行，结束后复核 |
| `bash start_sim.sh --headless` 或 `--sitl` | 同一套 PX4 和 Gazebo，无窗口 | 后台跑完整仿真 |
| `bash start_sim.sh --world-only` | Gazebo 场地，不启动飞控和任务 | 调整道具位置，可加 `--headless` |
| `bash check_config.sh --vehicle uav_l --profile config/local/uav_l/physical.yaml` | 离线解析实机参数，检查相机安装、传感器、机体包络和控制限制 | 无需 ROS Master，无法验证实际设备和标定是否正确 |
| `bash tests/run_offline.sh` | 算法单测与独立仿真，全程不启动 ROS Master | 开发回归 |
| `bash tests/run_ros.sh` | 所有示例及故障注入 | 检查传感器断流、接管、中止及结果记录 |
| `bash tests/run_ros.sh --sitl` | 对所有示例做 PX4 闭环测试 | 单场通常需要一至两分钟，受仿真负载影响 |

仿真脚本在 Linux 用户、挂载、进程和网络命名空间内运行，只开启回环网络。每次使用新 Master、临时 `/tmp` 和单独的日志目录。只有带 PX4 的仿真会在隔离环境内自动切换和解锁。请使用脚本启动，避免直接将仿真 launch 加载到其他 ROS 图。

## 依赖和工程结构

本仓为独立的 ROS 1 Noetic Catkin 工作空间，依赖同级 `~/uav_base_ws`，可通过 `UAV_BASE_WS` 指定其他路径。底座在本机已构建。迁移时先在底座运行 `bash build.sh sim` 或 `bash build.sh full`，确保有 `uav_bringup`、`uav_cam`、`uav_servo` 和 `uav_ctrl`。实机定位使用完整构建。赛事包不复制 FAST-LIO、雷达驱动、MAVROS 或控制器。

- 本机使用 Ubuntu 20.04、Python 3.8、NumPy 1.24.4、OpenCV 4.13.0、PyYAML、ROS 的 `tf`、`rospy`、`mavros_msgs` 和标准消息。Catkin 测试使用 `python3-nose`。仿真隔离需要 `unshare`、`mount`、`ip`、`timeout` 和可用的无特权用户命名空间。
- OpenCV 需包含 `cv2.aruco`。合成二维码还需要 `cv2.QRCodeEncoder_create`。机载可加载 ONNX 或分类模板，参见[识别配置](docs/perception.md)。本仓只附带合成图案生成代码。
- 可选 SITL 需要 `PX4_ROOT` 指向已编译 Gazebo Classic 插件的 PX4 工程，默认 `~/PX4-Autopilot`。使用底座的 `uav_sim` 包与 Gazebo ROS 插件。每次运行只在日志目录生成 Iris 副本。`scripts/add_range.py` 用 `libgazebo_ros_laser.so` 提供 `/v9/floor_scan`，场景节点换算为 `/floor_range`，另从同一 PX4 工程的 `models/lidar/model.sdf` 加载飞控测距，需已编译 `libgazebo_lidar_plugin.so`。
- [任务包](src/patrol_mission)内的 `sensors.py` 负责对时与系间变换，`perception.py` 处理图像观测，`planning.py` 和 `mission.py` 执行导航，`runner.py` 对接 ROS。场景、仿真、估分和回放工具与飞行决策隔离。
- [坐标与接口](docs/interfaces.md)列出传感器依赖、运行时保护和记录格式。[测试场景](docs/scene.md)说明哪些参数来自图纸，哪些是开发用假设。

## 实机准备

**当前交付已通过本地仿真。没有连接实机，配置模板默认禁止实机启动。** 赛方正式接口、资源限制和场地标定仍需核实。SITL 使用通用 Iris 动力学和 PX4 仿真定位，默认模型含模拟 GPS。此模式覆盖任务闭环，尚未验证无卫星条件下的机载定位。Gazebo 中的立柱和门框具有碰撞体。视觉模式的相机帧和点云由同一份场地参数合成。Iris 副本保留动力学，外观和碰撞尺寸按示例机体包络缩放。复核按配置的机体包络与采样轨迹做几何检查，无法验证实际电机、保护架、定位精度或接管效果。

以下以 `uav_l` 为例。旧的单文件机体配置已拆分，参见[文件分工和迁移说明](config/README.md#底座机体档案)。先准备本地任务配置和对应机体的巡防舵机配置。命令中的 `cp -n` 保留已有文件。

```bash
cd ~/uav_patrol_ws
mkdir -p config/local/uav_l
cp -n config/physical.yaml config/servo.yaml config/local/uav_l/
bash check_config.sh --vehicle uav_l --profile config/local/uav_l/physical.yaml
```

1. 在底座完成定位标定。视觉模式另外完成下视相机标定，核对机体 `servo/servo.yaml` 的 `port`、`baud`。在本工作空间 `config/local/uav_l/servo.yaml` 的 `physical` 段填写各路开合角、从飞控到投放口的三轴偏移及动作延时。核对通道与实际接线，无桨、空载检查每次仅动作一份。没有独立机械反馈时只能确认驱动写入。
2. 填写 `config/local/uav_l/physical.yaml` 的 `vehicle`、任务保护包络、起点、航向及发令通道。视觉模式按赛方样件配置五类识别资源和标记信息。两种模式都应核对场地净空、底座围栏、无卫星定位和接管机制。在核实机体和现场标定后才启用 `calibrated`。再次运行上面的离线检查。检查不会启动 ROS Master 或访问设备。
3. 在底座工作空间分终端启动同一机体的 `bash start_physical.sh --vehicle config/vehicles/uav_l`、`bash start_camera.sh --vehicle config/vehicles/uav_l` 和 `bash start_servo.sh --vehicle config/vehicles/uav_l`。纯定点模式跳过 `start_camera.sh`。只运行一套 MAVROS、定位、控制器和外设驱动。
4. 回到 `~/uav_patrol_ws`，执行 `bash start_physical.sh --vehicle uav_l --profile config/local/uav_l/physical.yaml`。入口复查配置并连接已启动的实机底座，不申请解锁或切换模式。发令和中止见[运行接口](docs/interfaces.md)。比赛中不得通过外部设备注入航点或任务答案。

退出任务进程不等于停桨。遇到 `STOPPED` 或接管、定位、链路异常时，按现场安全流程处置并核实飞控状态。确认上锁、无需继续处置后再按底座说明结束平台。下一场需新建控制器和任务会话。

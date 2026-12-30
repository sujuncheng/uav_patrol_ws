# uav_patrol_ws 低空巡防

按《低空安全巡防挑战赛》V9 阅读稿的图 1 至图 4、表 2 和表 6 实现。由下视相机读取任务码，结合机载定位与点云绕开五根桁架，优先从西向东穿过两面墙的门洞，分别向指定图像靶、火焰靶、滑轨人员靶投放中继器、消防物资和急救包。识别指定圆内的 ArUco 后对准固定圆心降落，等待底座确认停桨。

[飞行回放](docs/replay.html) · [验证记录](docs/validation.md) · [任务流程](docs/mission.md) · [识别参数](docs/perception.md) · [计分复核](docs/scoring.md)

## 在本机运行

Windows 入口 `F:\Projects\uav_patrol_ws` 是指向 Ubuntu-20.04 的目录符号链接，实际工作空间在 `/home/phoenixtech/uav_patrol_ws`。两处编辑的是同一份文件。请用 WSL 的 Linux 路径构建，避免经 `/mnt/f/Projects` 回访链接。

```powershell
wsl.exe -d Ubuntu-20.04 --cd /home/phoenixtech/uav_patrol_ws
```

## Gazebo 场地

WSL 中首次运行先执行 `bash build.sh`。本机已构建好，可直接选一条命令运行。图形模式需要 WSLg 或本地 X11 显示。

```bash
bash start_sim.sh --world-only           # 只看场地，关窗结束
bash start_sim.sh --gui --task 'port south'    # 带窗口自动跑一场
bash start_sim.sh --gui --keep-open      # 降落后保留窗口，关窗再生成回放
bash start_sim.sh --generate-only        # 只生成本次 world 和贴图
```

每次启动都从 [base.world](src/patrol_mission/worlds/base.world) 生成独立场地。固定的墙、起降点和轨道在 [simulation.yaml](src/patrol_mission/config/simulation.yaml) 中设置。修改 [objects.yaml](src/patrol_mission/config/objects.yaml) 可移动立柱、静靶、标记板和人员靶。保持 `seed: 0`，保存后重启即可，无需重新编译。可查看[改坐标示例](docs/scene.md)和 [Gazebo 运行截图](docs/gazebo.png)。

## 任务与回放

默认使用图 1 的近似布局和 `airport north`。任务码首词可选 `airport`、`port` 或 `parking`，次词为 `north` 或 `south`。非零种子打乱靶图类别并改变靶位、柱位和降落板偏置。参数只交给场景生成器。任务节点根据相机图像读码。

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
| `bash check_config.sh config/local/vehicle.yaml` | 离线解析实机参数，检查相机安装、传感器、机体包络和控制限制 | 无需 ROS Master，无法验证实际设备和标定是否正确 |
| `bash tests/run_offline.sh` | 算法单测与独立仿真，全程不启动 ROS Master | 开发回归 |
| `bash tests/run_ros.sh` | 所有示例及故障注入 | 检查传感器断流、接管、中止及结果记录 |
| `bash tests/run_ros.sh --sitl` | 对所有示例做 PX4 闭环测试 | 单场通常需要一至两分钟，受仿真负载影响 |

仿真脚本在 Linux 用户、挂载、进程和网络命名空间内运行，只开启回环网络。每次使用新 Master、临时 `/tmp` 和单独的日志目录。只有带 PX4 的仿真会在隔离环境内自动切换和解锁。请使用脚本启动，避免直接将仿真 launch 加载到其他 ROS 图。

## 依赖和工程结构

本仓为独立的 ROS 1 Noetic Catkin 工作空间，依赖同级 `~/uav_base_ws`，可通过 `UAV_BASE_WS` 指定其他路径。底座在本机已构建。迁移时先构建底座的 `sim` 或 `full` 模式。赛事包不复制 FAST-LIO、雷达驱动、MAVROS 或控制器。

- 本机使用 Ubuntu 20.04、Python 3.8、NumPy 1.24.4、OpenCV 4.13.0、PyYAML、ROS 的 `tf`、`rospy`、`mavros_msgs` 和标准消息。Catkin 测试使用 `python3-nose`。仿真隔离需要 `unshare`、`mount`、`ip`、`timeout` 和可用的无特权用户命名空间。
- OpenCV 需包含 `cv2.aruco`。合成二维码还需要 `cv2.QRCodeEncoder_create`。机载可加载 ONNX 或分类模板，参见[识别配置](docs/perception.md)。本仓只附带合成图案生成代码。
- 可选 SITL 需要 `PX4_ROOT` 指向已编译 Gazebo Classic 插件的 PX4 工程，默认 `~/PX4-Autopilot`。使用底座的 `uav_sim` 包与 Gazebo ROS 插件。每次运行只在日志目录生成 Iris 副本。`scripts/add_range.py` 用 `libgazebo_ros_laser.so` 提供 `/v9/floor_scan`，场景节点换算为 `/floor_range`，另从同一 PX4 工程的 `models/lidar/model.sdf` 加载飞控测距，需已编译 `libgazebo_lidar_plugin.so`。
- [任务包](src/patrol_mission)内的 `sensors.py` 负责对时与系间变换，`perception.py` 处理图像观测，`planning.py` 和 `mission.py` 执行导航，`runner.py` 对接 ROS。场景、仿真、估分和回放工具与飞行决策隔离。
- [坐标与接口](docs/interfaces.md)列出传感器依赖、运行时保护和记录格式。[测试场景](docs/scene.md)说明哪些参数来自图纸，哪些是开发用假设。

## 实机准备

**当前交付已通过本地仿真。没有连接实机，配置模板默认禁止实机启动。** 赛方正式接口、资源限制和场地标定仍需核实。SITL 使用通用 Iris 动力学和 PX4 仿真定位，默认模型含模拟 GPS。此模式覆盖任务闭环，尚未验证无卫星条件下的机载定位。Gazebo 中的立柱和门框具有碰撞体。相机帧和点云由同一份场地参数合成。Iris 副本保留动力学，外观和碰撞尺寸按示例机体包络缩放。复核按配置的机体包络与采样轨迹做几何检查，无法验证实际电机、保护架、定位精度或接管效果。

在本机首次配置时用以下命令复制模板，已有的本地配置会保留。

```bash
mkdir -p config/local
cp -n src/patrol_mission/config/vehicle.example.yaml config/local/vehicle.yaml
bash check_config.sh config/local/vehicle.yaml
```

原始模板会返回状态 2，提示尚未完成标定。每次调整后都可重新运行检查。脚本使用与任务节点相同的配置解析器，不连接 ROS Master，不创建发布器。

1. 对照 [vehicle.example.yaml](src/patrol_mission/config/vehicle.example.yaml) 修改被 Git 忽略的 `config/local/vehicle.yaml`。按机体实测值设置定位起点、航向、相机外参、飞行包络、速度上限及启动通道。核对起飞方向、实测净空、对地高度、底座围栏与接管机制。
2. 接入下视相机的标定与图像、`/cloud_registered`、`uav_servo`。按赛方正式样件配置五类目标、ArUco 字典与编号、轨道高度、投放口偏移、延时和舵机角度。`template_dir` 和 `onnx_path` 使用机载绝对路径。需要用正式数据替换仿真图案，缺少任一识别类别时离线检查会报错。无桨、空载分别验证三路机械动作，确认每次仅释放一份。未接机械反馈时只能记录指令时间和预计脱离时间。
3. 按底座说明完成独立的无桨检查。单独启动底座的 `start_physical.sh`、传感器与外设，仅保留一套 MAVROS 和控制器。机载定位按底座的 `docs/localization.md` 检查 Livox、FAST-LIO、里程计桥接和飞控融合。需确认无卫星信号时的定位质量。核实全部参数后，在本机副本中设 `calibrated: true`，再运行 `bash check_config.sh config/local/vehicle.yaml`。
4. 在赛事工作空间执行 `bash start_physical.sh config/local/vehicle.yaml`。脚本先复查配置文件，再确认底座使用实机模式。该入口只连接现有实机底座，不申请解锁或切模式。发令触发方式及中止语义见[运行接口](docs/interfaces.md)。准备状态下不要预先触发。比赛中不得通过外部设备注入航点或任务答案。

退出任务进程不等于停桨。遇到 `STOPPED` 或接管、定位、链路异常时，按现场安全流程处置并核实飞控状态。确认上锁、无需继续处置后再按底座说明结束平台。下一场需新建控制器和任务会话。

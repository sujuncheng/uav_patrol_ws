# 巡防参数

在 Windows 编辑 `F:\Projects\uav_patrol_ws\config`，在 WSL 编辑 `~/uav_patrol_ws/config`。两个入口指向同一目录。ROS 包内的 `src/patrol_mission/config` 是供 Linux 工具使用的兼容链接。保存后重新启动任务，源码工作空间无需重新编译。单独部署 Catkin 安装包时需更新安装目录内的配置。

## 先选要调的内容

| 想修改的内容 | 配置入口 | 主要字段 |
| --- | --- | --- |
| 纯定点开关、起点相对坐标、扫码内容、降高和悬停 | [fixed.yaml](fixed.yaml) | 第一项 `enabled`，另见 `qr`、`doors`、`pillars`、`targets`、`landing_markers`、`flight` |
| 搜索路线、离地与巡航高度、过门和绕行、悬停与跟踪 | [mission.yaml](mission.yaml) | `mission.search.points`、`search_z`、`route`、`observation`、`settle`、`tracking` |
| 速度引导、障碍聚类 | [mission.yaml](mission.yaml) | 顶层 `guidance` 与 `mapping`。底座仍独立限速 |
| 公开场地几何、二维码位置、门洞、降落圆、轨道与标记编号 | [field.yaml](field.yaml) | `start`、`qr`、`walls`、`circles`、`rail_center`、`person_z`、`aruco_id` |
| 识别资源和阈值 | [perception.yaml](perception.yaml) | `template_dir`、`onnx_path`、`labels`、`confidence`、`aruco_dictionary`、`rings` |
| ROS 接口、时间同步、控制周期、失联与发令阈值 | [runtime.yaml](runtime.yaml) | `topics`、`sensors`、`timing` |
| 三路通道、开合角、投放口三轴偏移和动作延时 | [servo.yaml](servo.yaml) | `physical` 用于实机，`simulation` 用于仿真。每路见 `outputs` |
| 实机选型、机载定位与赛场坐标关系、发令方式 | [physical.yaml](physical.yaml) | `vehicle`、`servo_file`、`radius`、`half_height`、`map_start`、`map_yaw`、`start_channel`、`calibrated` |
| 仿真基础世界、任务码、随机种子 | [simulation.yaml](simulation.yaml) | `base_world`、`field`、`objects`、`task`、`seed`、`jitter` |
| 仿真障碍、静靶、降落板偏置和人员靶运动 | [objects.yaml](objects.yaml) | `pillars`、`targets`、`marker_offsets`、`motion` |
| 虚拟相机、机体包络、运动学、Gazebo 窗口、PX4 测距和控制差异 | [simulator.yaml](simulator.yaml) | `camera`、`fast`、`offline`、`gui`、`sitl` |

视觉模式下 `mission.search.points` 是取景顺序，飞行过程中根据点云和识别结果重新规划。默认以 `reference_walls_x` 的两条参考墙轴换算 X 坐标。若已按实际场地填写所有取景点，将它设为 `null` 即可。坐标单位为米，角度为弧度，舵机开合角为度，时间为秒。V9 计分、时限、净场尺寸等规则约束保留在程序中。

## 起飞机头方向

按 H 到任务二维码中心的连线计算。视觉模式用 `field.yaml` 的 `qr - start`，纯定点模式直接用 `fixed.yaml` 的 `qr.center`。以东为 0°，朝北为 90°，逆时针为正。两个中心重合时无法确定航向，配置检查会提示修改位置。`physical.yaml` 的 `map_yaw` 用于定位坐标变换，按实际定位系标定。若定位系 +X 与机头同向且起飞时朝北，对应 `map_yaw` 为 1.570796327 rad。若定位系 +X 朝东，填 0。

## 纯定点参数

[fixed.yaml](fixed.yaml) 首项 `enabled` 切换模式。设为 `false` 时忽略下面的布场和动作参数，缺少此文件的旧目录也沿用视觉模式。打开后，仿真和实机使用同一套起点相对坐标。固定路线不会跟踪或避让临时出现的物体。

- H 为起飞时的机体中心，坐标为 `[0, 0, 0]`。所有位置按东、北、上填写，单位为米。南侧的 Y 可以为负。例子中的南降落标记 `[3.79, -0.08]` 表示向东 3.79 m、向南 8 cm。
- `qr.text` 格式为 `port south` 等六种组合。首词选 `airport`、`port` 或 `parking`，末词选 `north` 或 `south`。两道门填 XYZ。每根柱子填 XY 及完整边长。四块静靶和一块人员靶各填一个 XY。降落位置直接用 `landing_markers`。
- [field.yaml](field.yaml) 保留 H 在净场中的位置、墙南端、计分圆和人员靶高度。定点任务的门心覆盖原门坐标。仿真门框保持 1 m × 1 m 的开口，门心 Z 在 0.5 至 1.0 m 之间，默认 0.75 m。
- 固定搜索顺序复用 [mission.yaml](mission.yaml) 的 `mission.search`，原取景点仍按净场坐标填写。起飞前用柱子实际边长、机体包络和余量计算拐点。默认巡航高度 1.15 m，投放高度 0.70 m，投放前稳定 0.55 s。飞控先经过板中心，再按 [servo.yaml](servo.yaml) 的各路 FLU 偏移补偿投放位置。
- `flight.reference_lead` 需小于底座的 `max_carrot_dist`。在 `touchdown_entry_z`（默认 0.12 m）上方对正，定位水平误差不超过 `landing_align_xy`（默认 0.016 m）、速度不超过 `landing_speed`（默认 0.025 m/s）且连续稳定后才切入垂降。实际垂降速度由底座控制。`landing_tolerance` 控制锁桨后相对降落标记的验收半径。机体定位、下视测距（若已配置）、舵机与底座控制器仍需正常。
- 仿真固定人员板，忽略 `simulation.yaml` 的任务码和随机扰动。允许 `--task 'port south'` 覆盖本轮的二维码文本，同时更新场地和路线。显式传入 `--objects` 或非零 `--seed` 会报错。

## 运行时选择

```bash
cd ~/uav_patrol_ws
bash check_config.sh --sim
bash check_config.sh --sitl
bash start_sim.sh --generate-only
bash start_sim.sh --gui --task 'port south' --seed 0
```

可在被 Git 忽略的目录中保存一套独立参数。以下命令不覆盖已有文件。

```bash
mkdir -p config/local/practice
cp -n config/*.yaml config/local/practice/
# 例如修改 config/local/practice/mission.yaml 中的 search_z
bash check_config.sh --sim --config-dir config/local/practice
bash start_sim.sh --config-dir config/local/practice
```

- `--config-dir` 指定完整目录，优先于环境变量 `PATROL_CONFIG_DIR`。不指定时使用本目录。命令行相对路径从工作空间根目录计算。配置中的模型、模板、场地图和道具文件路径从所在 YAML 的目录计算。基础世界也支持 `package://patrol_mission/worlds/base.world`。
- `--config` 只更换场景入口，`--objects` 只更换道具文件。命令行 `--task` 和 `--seed` 优先。修改道具坐标后使用 `--seed 0` 可关闭随机扰动。参阅[场景示例](../docs/scene.md)。
- 仅 PX4 仿真叠加 `simulator.yaml` 中的 `sitl.mission` 与 `sitl.guidance`。要让两种模式相同，可将对应的覆盖段改为 `{}`。仿真默认使用自动生成的分类模板。测试自备识别模型时将 `generated_templates` 设为 `false`，并在 `perception.yaml` 中填入资源路径。
- 启动时生成本轮的 `logs/.../flight.yaml`，任务节点读取该快照。运行中改文件不会改变本轮飞行。实机不会加载 `objects.yaml`、`simulation.yaml` 或 `simulator.yaml`。仿真的 `scene.json` 留给场景和复核程序，视觉模式的任务节点无法从飞行参数中获得任务码、靶位、桁架位置或滑轨运动。

## 模式回归

可复制本目录的 YAML 到 `config/local/practice/`，再只修改副本的 `fixed.yaml`。以下命令依次检查六种任务码的离线、快速 ROS 和 PX4 仿真。定点模式固定种子为零，不打乱靶位。快速测试另外检查相机中断、接管、中止、舵机及反馈异常。

```bash
PATROL_CONFIG_DIR="$PWD/config/local/practice" bash tests/run_offline.sh
PATROL_CONFIG_DIR="$PWD/config/local/practice" bash tests/run_ros.sh
PATROL_CONFIG_DIR="$PWD/config/local/practice" bash tests/run_ros.sh --sitl
```

## 底座机体档案

实机统一读取 `${UAV_BASE_WS:-$HOME/uav_base_ws}/config/vehicles/<机体名>/`。用 `--vehicle` 可传机体名、相对底座的目录或绝对目录。已标定的任务配置若绑定了机体名，改用另一架时须另选对应任务配置。

| 机体目录内文件 | 用途 |
| --- | --- |
| `vehicle.yaml`、`mavros.yaml`、`lidar.json`、`mapping.yaml`、`control.yaml` | 由底座的 `scripts/vehicle.py platform` 校验。定位、飞控连接和控制器都由底座启动 |
| `camera/camera.yaml`、`camera/intrinsics.yaml`、`camera/extrinsics.yaml` | 用底座解析器读取原图话题、CameraInfo、分辨率和安装位姿。内外参文件也可按相机配置指定其他路径 |
| `servo/servo.yaml` | 只配置 `port` 与 `baud`，底座负责串口和 ROS 消息转发 |

如有下视测距，巡防可选读机体 `vehicle.yaml` 的 `downward_range`，填写 `topic`、`xyz` 和 `ground_range` 三个字段，分别是 Range 话题、探头三轴 FLU 安装位置和静止接地时的读数。未接入时省略。详见[运行接口](../docs/interfaces.md)。

## 巡防舵机参数

实机使用 [physical.yaml](physical.yaml) 的 `servo_file` 指向的文件，默认找它同目录的 `servo.yaml`。仿真固定使用选定配置目录内 `servo.yaml` 的 `simulation` 段。两种模式独立校验。可为不同机体各复制一对文件到 `config/local/<机体>/`，再通过 `--profile config/local/<机体>/physical.yaml` 选用。只使用实机的副本可以删除仿真段。

| 字段 | 填写方式 |
| --- | --- |
| `idle_deg` | 3 或 6 个空闲角度。数组长度必须与固件路数相同，未使用通道保持对应值 |
| `ack_timeout_s` | 等待串口驱动回执的上限，秒。超时即停止后续投放，不自动重发 |
| `release_feedback_topic` | 独立脱离传感器的话题。实机未接时保留空字符串，驱动回执只能确认已写入指令 |
| `outputs.relay`、`outputs.fire`、`outputs.aid` | 中继、消防、急救三个机构。每个都要独立指定以下字段 |
| `channel` | 从 0 起算，三路不能重复 |
| `closed_deg` 和 `open_deg` | 该路闭合角和打开角，0 至 180 的不同整数。后续命令保持已释放通道的打开角 |
| `position_flu_m` | 从飞控原点到该路投放口中心的三轴偏移，按前、左、上排列，单位米。例如左侧为正 Y，下方为负 Z |
| `latency_s` | 该路从发出指令到物资脱离的实测时间，单位秒，可填 0 至 0.999 |

**上电角和任务闭合角分开生效。** 底座现有两版固件上电或复位时都先写 90°。巡防节点启动时不会自动驱动机构。发送投放指令时，整板数组才采用已配置的闭合角、打开角和未使用通道的空闲角。实机应在无桨、空载条件下确认复位位置和动作方向。

配置中只有 `physical` 的实测值可用于相应机体。模板空值会使实机检查失败。巡防使用各自的水平偏移修正对准位置，并把急救机构的实际高度和延时用于动态靶预测。仿真节点按同一套指令和回报时序执行，复核时计入每一路的三轴偏移。

旧的单文件机体参数不再加载。将定位起点、航向、发令通道和任务保护包络迁到 `physical.yaml`，将识别和导航参数分别迁到 `perception.yaml` 和 `mission.yaml`。将旧机体舵机档案里的通道、空闲角、开合角、偏移和回执超时转存到巡防 `servo.yaml`。底座机体舵机档案只保留串口和波特率。请先完成标定、无桨联调和[实机准备](../README.md#实机准备)，再启用实机。

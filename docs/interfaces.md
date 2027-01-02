# 运行接口与边界

具体话题与时序见 [runtime.yaml](../config/runtime.yaml)。下列数值为默认设置，实际配置保存在每轮的 `flight.yaml`。控制器要求定位和速度指令使用 `map` 坐标系。相机和舵机串口从[底座机体档案](../config/README.md#底座机体档案)解析，机构配置见巡防 [servo.yaml](../config/servo.yaml)，识别参数见 [perception.yaml](../config/perception.yaml)。

## 坐标和观测

内部任务坐标使用米和弧度。`fixed.yaml` 和 `fixed_route.yaml` 使用相对 H 的坐标。内部场地坐标原点是 5 × 5 m 净场的西南角，X 向东、Y 向北、Z 向上。地垫铺装的 5.4 m 外缘不能作为围栏。地图右上为东北，航向正角沿俯视逆时针。

- H 中心为 (0.45, 0.70)。下视相机默认光轴朝下，图像上方指向机头，右方指向机体右侧。
- 两种模式的场地航向为 `atan2(QR_y - H_y, QR_x - H_x)`。只在本轮开始前计算一次，飞过任务码后也保持该方向。视觉控制器使用场地航向误差计算偏航角速度。定点控制器在 `POSE_REF` 姿态中使用场地航向减 `map_yaw`。实机在起飞前按此方向摆好，底座待命阶段仍保持当前姿态。
- 设定位系起飞点为 `map_start`，定位系 +X 在场地中的方向为 `map_yaw`，起飞垫中心为 S0。场地位置由 `S0 + Rz(map_yaw) × (p_map - map_start)` 求得。控制速度只做逆旋转。MAVROS 的 `map` 与已配准点云须共用方向和零点，偏差需要先通过底座标定或转换节点消除。
- 从底座 `camera/extrinsics.yaml` 的 `mount_xyz_q` 读取 `base_link → camera_link`，再合成底座定义的光学轴旋转。计算得到的 `camera_xyz` 是光心在前左上机体系中的坐标。矩阵 `body_from_optical` 的三列分别是图像右、下、前在机体系中的轴向。代码检查正交性及右手系，按采样时刻使用机体完整四元数。
- 若使用下视测距，在底座机体目录 `vehicle.yaml` 的 `downward_range` 中配置 `topic`、探头机体安装平移 `xyz` 和静止时读数 `ground_range`。按姿态修正斜距和杠杆臂。仅适用于平整、无遮挡地面。滑轨、靶板、横梁等可能引入阶跃，应在上游处理。缺失或延迟超过 0.12 s 时丢弃对应位姿。省略该字段时使用定位系 Z 减起飞高度。SITL 选择测距，实机需据机载硬件配置。

| 输入 | ROS 类型 | 约定 |
| --- | --- | --- |
| `/mavros/local_position/pose` | geometry_msgs/PoseStamped | map，位置和有效单位四元数，单调时戳 |
| `/cloud_registered` | sensor_msgs/PointCloud2 | 默认 camera_init，已配准 XYZ float32，单位米 |
| `/usb_cam/image_raw` | sensor_msgs/Image | bgr8 或 rgb8，光学帧 |
| `/usb_cam/camera_info` | sensor_msgs/CameraInfo | 校验机体档案、图像、帧名、分辨率、K、D 和畸变模型。支持 plumb_bob、rational_polynomial、equidistant |
| 可选下视测距 | sensor_msgs/Range | 沿机体负 Z，量程内，单位米 |
| `/uav_ctrl/state` 和 `/uav_ctrl/ready` | std_msgs/String 和 Bool | 飞控控制权和底座健康状态 |
| 可选 `/mavros/rc/in` | mavros_msgs/RCIn | 只读发令开关 |

相机处理在独立工作线程运行，优先使用最新帧。图像与位姿允许偏差 0.10 s，有前后两帧时进行位置线性插值和四元数球面插值。CameraInfo 需在 0.12 s 内，点云在 0.25 s 内。实际飞行需验证高速运动对应的投影误差。各输入消息必须同钟，不同机体的相机话题由各自的 `camera/camera.yaml` 决定。

## 定位与仿真差异

- 实机部署复用 `~/uav_base_ws` 中的 Livox 驱动、FAST-LIO、里程计桥接、MAVROS 和控制器。按底座的 `docs/localization.md` 核对 `/Odometry`、`/mavros/odometry/out`、`/localization/quality`、`/uav_ctrl/localization_status`。检查飞控是否真正融合机载里程计。任务程序读取融合后的本地位姿和机载点云，不能从 ROS 话题有消息推断飞控定位正确。
- 运动学测试替身提供本地坐标，PX4 测试复用底座的 Gazebo Classic Iris 及模拟 GPS。两个模式都未模拟 Livox 扫描线、FAST-LIO 漂移和室内定位丢失后的全部行为。传感器观测由场景进程单独发布，飞行程序仅接收公开场地基准和传感器配置，不读取 Gazebo 模型状态、随机道具坐标或复核文件。
- SITL 内置两条独立对地测距链路。场景节点将 `/v9/floor_scan` 的 15 束下视激光按姿态投影，取有效读数中的次远距离过滤窄门槛，任务接收 `/floor_range`。仿真飞控从 Gazebo 的 lidar 插件接收测距以放慢末段下降。为保持机体惯量分布，传感器模型的质量中心与机体基准重合，只移动测量光心和外观。PX4 光心在前左上机体系为 (0.28, 0, 0.22) m，PX4 前右下坐标系对应 (0.28, 0, −0.22) m。
- `start_sim.sh --sitl` 在仿真进程内设置 Iris 的悬停推力 0.706、自动降落速度 0.60 m/s 和近地速度 0.30 m/s。这些值用于本机通用模型。实机脚本不写入飞控参数。

## 发令、飞行和中止

先由底座的实机、相机（仅视觉模式）、舵机入口分别加载同一目录，巡防只连接这些节点。启动时核对底座实机模式，并检查标准节点公开的 MAVROS 目标系统 ID、相机配置路径和串口参数是否存在冲突。机体有多份配置时，先核对所用档案与实际设备一致。

1. 实机用校准后的配置启动任务节点。控制器进入 `HOVER`，`ready` 为真，传感器和发布链路有效时，`/patrol/phase` 发布 `READY`。三分钟准备上限从节点预检开始计。按现场发令时刻触发，等待底座期间也受 30 s 起飞时限约束。
2. `start_channel` 为 1 至 18 时监听对应 RC 开关从低于 1300 到高于 1700 的新鲜切换，开机已在高位不会触发。为 0 时启用机载 `/patrol/start`，类型为 std_srvs/Trigger，仅接受一次无参数发令。仅供机载启动适配器对接，仿真由本地场景自动触发。没有任务答案或航点输入接口。
3. 视觉模式的任务节点以约 20–25 Hz 向 `/uav_ctrl/cmd_vel` 发布带时间戳的 geometry_msgs/TwistStamped，单位 m/s 与 rad/s。水平按向量限速，垂直与偏航独立限幅，水平阻尼可配置。底座还会执行自身限幅与失联保护。不要同时运行其他位置、速度或示例任务发布者。
4. 位姿超过 0.25 s、视觉模式感知超过 0.60 s 或点云超过 0.75 s、控制器或时钟过期、围栏越界、任务超时均会结束本轮。通过机载 `/patrol/abort` (std_srvs/Trigger) 可中止。若仍持有有效速度控制权，节点尝试发布一次零速度。已接管时不再发指令。任务中止不等同于降落、停桨或飞控急停。
5. 视觉模式正常结束只请求一次 `/uav_ctrl/land`，接受请求后交给底座处理。需底座经历 AUTO.LAND 并在上锁后报告 LANDED，且最近多个位姿平稳、接近地面、落点满足约束。任务节点没有独立桨速传感器。若收到 LAND_FAILED、LINK_LOST、RELEASED 或 DISARMED 等异常终态，应检查实际飞控与现场情况。

## 纯定点指令

- 定点模式跳过相机驱动、模板和推理配置，不订阅相机或配准点云。底座定位、机体标定、测距（如配置）、发令、舵机和人工接管检查仍有效。底座需支持 `POSE_REF` 和 `TOUCHDOWN`。起飞前核对控制器围栏和参考点距离。
- 任务节点独占 `/uav_ctrl/cmd_pose_ref`，默认每 0.02 秒发送带当前时间戳的 `geometry_msgs/PoseStamped`。航点由场地坐标逆变换到 `map`。有测距时用当前定位高度与测距高度差修正垂直基准。
- 最后接近降落标记时释放航向，使用全零姿态四元数。低位稳定后，同一节点改发 `/uav_ctrl/cmd_touchdown`，XY 与最后的参考点一致，Z 固定为预计静止时的定位高度。底座保持 OFFBOARD 水平定点并限速垂降。由底座确认飞控在地面、速度和姿态稳定后请求正常锁桨。任务需观察到 `TOUCHDOWN` 和 `LANDED`，并确认位置和姿态稳定。
- 定点任务不调用 `/uav_ctrl/land`，不直接申请解锁、锁桨或切换飞控模式。中止时停止发送参考点。底座和飞控各自的失联、定位、围栏等故障保护仍有效，异常时可能触发应急降落。

## 投放链路

`/uav_servo/command` 使用 std_msgs/Int32MultiArray。数组第一个值是正整数 ID，其余为 3 路或 6 路的完整角度。三个载荷键 `relay`、`fire`、`aid` 映射到互不相同的通道，下标从 0 开始。后续命令保留已释放通道的角度。巡防节点不会在启动时下发初始化动作。底座现有固件复位时先写入 90°，请在无桨空载时确认机构的上电状态和命令角度都合适。每份物资只尝试释放一次，收不到同 ID 的 `/uav_servo/ack`（std_msgs/Int32）时，按巡防 [servo.yaml](../config/servo.yaml) 的 `ack_timeout_s` 超时报错并停止后续投放。

在巡防 `servo.yaml` 对应模式下配置 `release_feedback_topic` 时，额外订阅 [patrol_mission/ReleaseStamped](../src/patrol_mission/msg/ReleaseStamped.msg)。机械脱离传感器需回填命令 ID、物资键和脱离采样时刻，超出 `timing.release_feedback_s` 未确认即中止，默认 1.5 s。仿真在 `/uav_servo/released` 发布模拟脱离。底座原装固件只提供写入回执，现场若无独立反馈，请勿把预计脱离时间当成实际测量。当前机构未实测，模板舵机值不可直接用于实装。

## 机载记录复盘

任务进程退出后，在赛事工作空间根目录执行 `python3 scripts/inspect_flight.py 本场日志目录`。参数取自启动时打印的目录。工具在该目录写入或更新 `telemetry.html`，用浏览器打开后可从任务事件、时间轴或曲线上定位到同一个采样点。这一工具仅依赖 Python 标准库，不连接 ROS Master 或飞控。

- 只用机载端的 `flight.jsonl`、`events.jsonl` 和可选的 `result.json`。没有场景文件的实机数据或中途停止的仿真也可查看。尚未生成任何航迹采样时，直接查看预检或启动失败原因。
- 图上显示场地系估计轨迹、当前导航目标、估计高度、感知帧时间差及底座状态。位置和高度是机载估计值。显示的时间差包括传输、排队和推理时间，无法单独确定哪个环节最慢。
- 该页面不估分。仿真结束后的几何复核使用另一份 `replay.html`，由启动脚本自动生成。

## 记录和复核

| 文件 | 内容 |
| --- | --- |
| `config.json` | 本场加载的参数快照 |
| `flight.jsonl` | 场地位姿、目标、观测与障碍、阶段、底座状态 |
| `events.jsonl` | 发令、离地、阶段、任务事件、降落请求与终态。time 为发令后秒数，ros 为 ROS 时钟 |
| `fixed_route.yaml` | 纯定点航点表，含目标航向 `yaw_rad`、位置、阶段、标签及投放口。识别提示按节点产生，`identified.should_drop` 区分投放和跳过，不生成图片或视觉估分 |
| `NN_类别.png` | 视觉模式的任务码、三个投放靶及 ArUco 的对应帧。先持久化识别记录，再允许释放 |
| 视觉投放事件 | `identified` 含类别、检测时刻、图像和任务码。依次记录 `release_command`、`servo_ack` 及可选 `release`，以后者为机械脱离时刻 |
| `result.json` | 本轮程序结束原因和飞控确认状态 |
| `scene.json`、`patrol.world`、`assets/` | 生成的实体场地、物体布局快照和本次贴图，参见[场地配置](scene.md) |
| `fixture.jsonl` | 仅本地仿真端记录的轨迹、场景条件和外围设备事件，任务程序不读取 |
| `review.json`、`replay.html` | 仿真退出后由 scripts/review.py 复核。估分无法替代首次触靶、碰撞和压线的正式判罚 |

起点与任务码决定起飞航向。新生成的 `spawn.txt` 按 X、Y、航向（弧度）记录初始姿态。两种模式的 `review.json` 在 `heading` 下记录目标角度、初始定位角度和从起飞到扫码的最大角度偏差，单位为度。

定点模式的 `flight.jsonl` 用 `sample_time` 记录定位时间，`objects` 和 `obstacles` 为空。仿真复核将每个 `waypoint` 对应的实际任务目标与航点表比较，检查门洞、柱子、三次投放、全程 OFFBOARD 和锁桨信号。`review.json` 的 `marker_offset_m` 为模拟器根据飞控定位复核的降落标记误差。若安装了 `pyulog` 且有对应 PX4 真值记录，另在 `physics` 下给出物理轨迹的落点误差、机身离柱子最小水平净空和垂降时的航向变化范围。真值只供飞行结束后复核。

任务时钟为 `rospy.Time`，仿真时使用 `/clock`。控制节点和指令新鲜度还带有独立的运行时检查。比赛限时的起点按项目区分，降落请求或接近地面不会提前停止计时。

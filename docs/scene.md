# 巡防场地与仿真

![Gazebo 中的巡防场地](gazebo.png)

## 纯定点布场

打开 [fixed.yaml](../config/fixed.yaml) 首项后，以下视觉模式的随机物体表停用。用起飞点相对坐标配置二维码、门、柱子、全部投放板和降落标记。墙和五根柱子的碰撞体与外观均为长方体，门框按所填高度分成上、下两段。人员板保持在 `targets.person`。场地只制作展示贴图，不生成相机模板，不发布图像或点云。

运行 `bash start_sim.sh --generate-only` 检查本轮的 `patrol.world` 和起点相对的 `fixed_route.yaml`。完整仿真通过后，打开 `replay.html` 勾选“显示起飞前规划的航线”，可对照航点和定位轨迹。

## 修改位置

视觉模式下，坐标原点在 **5 × 5 m 净场西南角**，向东为 +X，向北为 +Y，向上为 +Z，单位是米。外侧 5.4 × 5.4 m 地垫的边缘与原点相差 0.20 m。各道具 XY 均指中心。默认值根据 V9 示意图和标注设置，未标注的位置和外观是训练示例。

从工作空间根目录运行。可直接修改 [objects.yaml](../config/objects.yaml)，也可以复制一份做试验，避免覆盖默认布局。

```bash
cd ~/uav_patrol_ws
mkdir -p config/local
cp -n config/objects.yaml config/local/training.yaml
# 保存对 training.yaml 的改动后，选一条启动
bash start_sim.sh --world-only --objects config/local/training.yaml --seed 0
bash start_sim.sh --gui --objects config/local/training.yaml --seed 0
```

`--objects` 指定完整道具文件。`--config` 可换整份 [simulation.yaml](../config/simulation.yaml)。`--config-dir` 可更换[整套巡防参数](../config/README.md)，包括仿真相机、控制器参数和识别资源。命令行相对路径从工作空间根目录解析，YAML 内的相对路径从该 YAML 所在目录解析。复制场景入口到其他目录时请同步调整 `field` 和 `objects` 的路径。`package://patrol_mission/` 指向当前 ROS 包。`--seed 0` 严格使用指定坐标，正整数种子用于可复现的随机布场。修改后重启生效，不需要编译。程序会检查字段、尺寸范围和部分重叠条件，任意改动后仍需确认飞行通道可用。

### 巡防道具

在 [objects.yaml](../config/objects.yaml) 内修改对应行。下面的每行都是示例值，保留文件中其余字段。

| 字段 | 示例 | 含义 |
| --- | --- | --- |
| `pillars.T1` 至 `T5` | `T1: [1.55, 3.05]` | 五根实心柱的底面中心，每根 0.20 × 0.20 × 1.80 m |
| `targets` | `fire: [1.75, 1.85]` | 靶心位置。其余键为 `airport`、`port`、`parking` |
| `marker_offsets` | `north: [0.08, -0.05]` | 北侧标记板相对计分圆的偏移，南侧用 `south` |
| `motion` | `initial: -0.25`、`direction: north`、`speed: 0.15` | 初始位置相对轨道中点，向北为正。速度单位 m/s，设为 0 可固定人员靶 |

`motion.travel` 是单程长度，最大 1.50 m。`initial` 不能超过半个行程。`delay` 表示启动前的等待秒数。人员靶往返运动，场地预览从加载起计时，完整任务从发令起计时。

在 [field.yaml](../config/field.yaml) 调整 `walls.left` 和 `walls.right`。`x` 是墙轴，`south_y` 是南端坐标，`door_y` 是洞口中心的绝对 Y 坐标。两侧墙板、门槛和上梁都是长方体，每面墙长 3.40 m、高 1.50 m、厚 0.052 m。上下梁各高 0.25 m，中间留出 1 × 1 m 的真实通道。`start`、`qr`、`circles`、`rail_center` 分别移动起飞坪、任务码、计分圆和滑轨。`person_z` 设人员靶面高度，`aruco_id` 设两块标记板的共同编号。

四个静靶、任务码和标记板使用地面贴图，滑轨和移动靶板有实体。任务码用 `--task 'port south'` 等选项切换。投放结果按轨迹、脱离时刻与目标位置计算。

## 生成与查看

[启动脚本](../start_sim.sh) 调用 [场景生成器](../scripts/scene.py)，读取 [基础 world](../src/patrol_mission/worlds/base.world) 中的地面、光照、相机和物理设置，再添加地垫与各道具。`--generate-only` 只写文件。`--world-only` 仅启动场地预览，关闭窗口或按 Ctrl+C 退出。`--gui` 跑完整 PX4 仿真，`--keep-open` 可让窗口在降落后保留。`--headless` 使用相同的 PX4 和 Gazebo 场地，不开窗口。不加参数运行快速 ROS 运动学测试。

生成目录是终端输出的 `logs/sim_*`。`patrol.world` 与 `assets/` 配套使用，生成的资源路径指向原目录。`scene.json` 固定该场布局供仿真与复核使用。`public.yaml` 仅包含公开的场地基准和标定参数。运行飞行任务时，另有 `flight.yaml` 与 `simulator.yaml` 分别保存任务端和仿真端的有效参数。飞行程序不从布局读取待识别的道具位置。修改参数请编辑 YAML，下次启动会重新生成文件。在 Gazebo 窗口中临时拖动模型不会同步到合成传感器或回放。

Gazebo 负责场地显示、实体碰撞、PX4 飞行动力学和下视测距。相机与配准点云由同一场地快照另行合成。Iris 的外观和碰撞范围缩放到任务示例包络，电机力臂与惯量沿用仿真模型。原始 PX4 和底座文件不变。复核使用几何轨迹估算，无法作为实际接触判定或正式比赛成绩。

**窗口提示**　启动脚本仅开放本地回环网络。Gazebo Classic 的在线模型库可能提示 `Could not resolve host: fuel...`，本地场地无需下载模型。手动关窗后若 ROS 显示 `REQUIRED process [gazebo_gui-…] has died` 且紧跟 `process has finished cleanly`，表示查看器正常退出并触发该场仿真关闭。若窗口初始化时崩溃，启动脚本会自动重试一次。

## 本地巡防相机与场地测试

`patrol_mission.scene.Scene` 供本机离线试验使用。正式任务只使用机载传感器与赛方开放接口。场景中的靶位、人员运动和计时值均留在仿真端，不能送入飞行决策节点。

```bash
cd ~/uav_patrol_ws
PYTHONPATH=src/patrol_mission/src python3 -m unittest discover -s tests -p 'test_scene.py' -v
```

用例覆盖移动靶、相机水平偏置和不同航向下的五类靶图定位、两处同码降落标记、任务码、门洞净空与不同种子的布置。测试用 Python 3.8、NumPy 1.24.4、OpenCV 4.13.0，图像生成需要 `cv2.QRCodeEncoder_create` 和 `cv2.aruco`。

## 运行约定

`Scene(template_dir, task="airport north", seed=0)` 在空目录写入五类合成参考图。建议用 `tempfile.TemporaryDirectory()` 独立创建。模板使用飞机、轮船、停车、火焰和人员简图，只用于本机验证图像识别和坐标变换。`task` 接受 V9 的六种任务码原文。零号种子采用从图 1 读取的近似示例靶位、柱位和标记偏置。非零种子对柱位和靶位施加厘米级扰动，打乱静靶类别并改变两张标记板在圆内的偏移量。

| 接口 | 内容 |
| --- | --- |
| `render(t, pose)` | 返回 640 × 640 的 BGR 下视图和 3 × 3 内参。水平、垂直视场各 90°，焦距均为 320 px。`pose` 为净场中的 (东，北，高，偏航)，米和弧度 |
| `cloud()` | 返回两面墙与五根桁架的 5 cm 间隔表面采样，N × 3，场地坐标，单位为米 |
| `targets(t)` | 返回各类靶心位置，用于场景绘制与离线评估。`t` 为仿真经过秒数 |

默认相机光心与机体原点重合，镜头正下视，图像上方向机头，偏航 0 时机头向东。仿真按起点指向任务二维码的方向生成初始偏航，当前布场朝北。每轮的 `spawn.txt` 依次记录起点东坐标、北坐标和航向弧度。靶面在地面，人员靶测试高度 0.08 m，沿 x=4.30 m 的轨道以 0.20 m/s 在 y=1.75 至 3.25 m 往复运动。标记使用 `DICT_4X4_50` 里的 7 号，板边长 0.40 m。上述高度、运动参数、字典、编号和标记尺寸是本地假设。正式配置需按赛方样件和实测信息更新。

默认墙轴位于 x=1.00 m 与 3.40 m，门洞中心分别在 y=1.90 m 与 3.10 m。两门均宽高 1 m，底边离地 0.25 m。点云覆盖整个场地，不含传感器遮挡、测距噪声或误差漂移。相机渲染仅叠加地面与人员靶两个平面，未模拟墙柱遮挡、镜头畸变、曝光波动或运动模糊。测试结果不代表实飞性能。

# 巡防单场离线复核

`patrol_mission.scoring.score` 按 V9 表 2 和表 6 对一场复核记录计算分项和总分。计分器只供结束后复盘，不向任务节点提供任何数据。所有时间单位为秒，以裁判发令为 0。所有距离单位为米。图像引用、实际释放、首次接触、碰撞、降落状态均由复核者根据日志和录像确认。函数不访问图像文件，也不从舵机回执推断已成功投出。

## 运行示例

```bash
cd ~/uav_patrol_ws
PYTHONPATH=src/patrol_mission/src:tests python3 - <<'PY'
from patrol_mission.scoring import score
from test_scoring import example
print(score(**example()))
PY
PYTHONPATH=src/patrol_mission/src python3 -m unittest discover -s tests -p test_scoring.py -v
```

示例应得 87 分。起飞 5 分，两门 10 分，急救 17.5 分，消防 10.5 分，中继 20 分，降落 20 分，安全 4 分。`tests/test_scoring.py` 的 `example()` 给出完整记录结构。

## 输入字段

| 字段 | 复核口径 |
| --- | --- |
| `takeoff_at`、`task` | 实际离地时刻和复核用正确任务码。30 秒内含边界有效，巡防限时从离地起算 300 秒 |
| `valid`、`interrupted_at` | 越界、超高、飞越桁架或墙顶、接管等判无效的场次传 `valid=False`。仅需截断复核时传中止时刻，超时或中止保留截止前完成项目 |
| `qr` | `text` 是机载记录的原始码文，`t` 是读取时间，`image` 为经核对的图像引用。中继需正确原文，降落还要求时间和图像 |
| `passes` | 每条含 `t`、`gate`（`left` 或 `right`）、`eastbound`、`clear`。末项表示机体及保护架经门洞全部越过出口面。每门最多记一次 |
| `drops` | 每条表示一次已确认的实际投出。下表详列字段。每类物资只取首次投出 |
| `landing` | `t` 为接地时刻，`stopped_at` 为停桨时刻，`stable` 表示机体直立并停稳。`circle` 指实际降落圆，取 `north` 或 `south`。`center_m`、`outer_m` 分别为机体中心和整机投影最远点到固定计分圆心的距离 |
| `landing.aruco` | `circle` 是正确标记被识别时所在的圆，`t`、`image` 表示识别时刻和图像引用。标记与二维码均需在接地前识别并留证 |
| `contacts` | 每条为 `(物体标识, 接触开始, 接触结束)`。以实际物体区分墙、桁架和防护网。同一物体的连续或重叠区间合并，分离后再碰另计 |

| 每条投放记录 | 复核口径 |
| --- | --- |
| `payload` | 实际物资，急救包 `aid`、模拟消防物资 `fire` 或模拟中继器 `relay` |
| `released_at`、`release_logged` | 实际释放时刻，以及是否存在对应程序日志。实际投出而缺少日志时，将后者设为 `False` |
| `observed` | 释放前的 `kind`、`t`、`image`，分别表示识别类别、时间和图像引用。类别为 `person`、`fire` 或码文首词 |
| `target`、`hit_at`、`first_contact` | 实际命中靶类别、接触时刻、是否首次接触即落在靶面。先落地再弹入或滚入时末项置 `False` |
| `distance_m` | 接触瞬间物资中心垂直投影与该时刻靶心的水平距离。0.18、0.24、0.30 m 分别为内、中、外环含边界半径 |

时间截止取离地后 300 秒、降落停桨、中止三者最早者。投出时间在截止前而首次接触已超时，不记命中分。全机投影含保护架与起落架，以 0.5 m 为计分圆半径。安全分只在三类物资均已投出且降落得分时计算，命中与否不影响这一条件。

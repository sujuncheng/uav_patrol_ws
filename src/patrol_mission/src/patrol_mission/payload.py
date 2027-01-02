"""Single outstanding all-channel command. A timeout never causes a second release."""
import secrets

from .parameters import keys, number, whole


ROLES = ("relay", "fire", "aid")


def configure_servo(cfg, source, *, simulation):
    """Translate the selected patrol mechanisms to full-board commands and FLU offsets."""
    mode = "simulation" if simulation else "physical"
    if mode not in source or set(source) - {"physical", "simulation"}:
        raise ValueError("请检查巡防 servo.yaml，缺少 " + mode + " 或混入了串口等额外字段")
    board = keys(source[mode], ("idle_deg", "ack_timeout_s", "release_feedback_topic", "outputs"),
                 "servo."+mode)
    idle = board["idle_deg"]
    if not isinstance(idle, list) or len(idle) not in (3, 6):
        raise ValueError("servo.idle_deg 必须与固件的 3 或 6 路一致")
    for angle in idle:
        whole(angle, "servo.idle_deg", 0, 180)
    number(board["ack_timeout_s"], "servo.ack_timeout_s", .1, 5.)
    feedback = board["release_feedback_topic"]
    if not isinstance(feedback, str) or (simulation and not feedback):
        raise ValueError("请检查 release_feedback_topic，仿真需要脱离回报话题")
    outputs = keys(board["outputs"], ROLES, "servo.outputs")
    closed, opened = idle.copy(), idle.copy()
    channels, offsets, delays = {}, {}, {}
    for role in ROLES:
        name = "servo.outputs."+role
        row = keys(outputs[role], ("channel", "closed_deg", "open_deg", "position_flu_m", "latency_s"),
                   name)
        index = whole(row["channel"], name+".channel", 0, len(idle)-1)
        if index in channels.values():
            raise ValueError("三个投放口不能复用同一舵机通道")
        channels[role] = index
        closed[index] = whole(row["closed_deg"], name+".closed_deg", 0, 180)
        opened[index] = whole(row["open_deg"], name+".open_deg", 0, 180)
        if closed[index] == opened[index]:
            raise ValueError(name+" 的开合角不能相同")
        mount = row["position_flu_m"]
        if not isinstance(mount, list) or len(mount) != 3:
            raise ValueError(name+".position_flu_m 需要相对飞控的 [前, 左, 上] 三轴偏移，单位米")
        offsets[role] = [number(v, name+".position_flu_m", -2., 2.) for v in mount]
        delays[role] = number(row["latency_s"], name+".latency_s", 0., .999)
    cfg["servo"] = dict(channels=channels, closed_deg=closed, open_deg=opened,
                        ack_timeout_s=board["ack_timeout_s"], release_feedback_topic=feedback)
    cfg["mission"].update(release_offsets=offsets, servo_latency=delays)


class Payloads:
    def __init__(self, config):
        self.angles = list(config["closed_deg"])
        self.opened = list(config["open_deg"])
        self.channels = config["channels"]
        count = len(self.angles)
        if (count not in (3, 6) or len(self.opened) != count
                or set(self.channels) != set(ROLES)
                or len(set(self.channels.values())) != 3
                or any(type(i) is not int or not 0 <= i < count for i in self.channels.values())
                or any(type(a) is not int or not 0 <= a <= 180 for a in self.angles+self.opened)
                or any(self.angles[i] == self.opened[i] for i in self.channels.values())):
            raise ValueError("Invalid servo configuration")
        self.next_id = 1+secrets.randbelow(2**31-5)
        self.pending = None
        self.sent = set()

    def prepare(self, payload, now):
        if self.pending or payload in self.sent or payload not in self.channels:
            raise ValueError("Duplicate, unknown, or unconfirmed release")
        index = self.channels[payload]
        self.angles[index] = self.opened[index]
        self.pending = self.next_id, payload, now
        self.sent.add(payload)
        self.next_id += 1
        return [self.pending[0]] + self.angles

    def confirm(self, command_id):
        if self.pending and self.pending[0] == command_id:
            self.pending = None
            return True
        return False

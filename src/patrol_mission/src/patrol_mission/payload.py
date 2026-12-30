"""Single outstanding all-channel command. A timeout never causes a second release."""
import secrets


class Payloads:
    def __init__(self, config):
        self.angles = list(config["closed_deg"])
        self.opened = list(config["open_deg"])
        self.channels = config["channels"]
        count = len(self.angles)
        if (count not in (3, 6) or len(self.opened) != count
                or set(self.channels) != {"fire", "relay", "aid"}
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

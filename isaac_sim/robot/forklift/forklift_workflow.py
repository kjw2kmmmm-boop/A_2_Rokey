"""Offline workflow prototype. Commands are messages, never hardware actions."""
from dataclasses import dataclass
import json


@dataclass(frozen=True)
class Command:
    id: int
    tank: str
    action: str
    target: str


class Workflow:
    # Each route has a drop before process work, then a second pickup for outbound transport.
    pickup = ("drive", "align_pickup", "insert_forks", "lift")
    dropoff = ("drive", "align_dropoff", "lower", "withdraw_forks")

    def __init__(self, order, stations, reject_target):
        self.order = tuple(order)
        self.stations = tuple(stations)
        if not self.order or len(set(self.order)) != len(self.order):
            raise ValueError("Provide a nonempty, unique pickup order.")
        if not self.stations or set(self.order) & set(self.stations):
            raise ValueError("Provide stations separate from storage slots.")
        if not reject_target or reject_target in self.order + self.stations:
            raise ValueError("Provide a separate reject handoff target.")
        self.reject_target = reject_target
        self.index = 0
        self.command_id = 0
        self.pending = []
        self.active = None
        self.blocked = False
        self.state = "idle"
        self.loaded = False
        self.station_result = None
        self.log = []

    def _record(self, event, **details):
        self.log.append(dict(event=event, **details))

    def _next(self):
        if self.blocked or self.active:
            return
        if self.pending:
            action, target = self.pending.pop(0)
            self.command_id += 1
            self.active = Command(self.command_id, self.order[self.index], action, target)
            self._record("command", id=self.active.id, tank=self.active.tank, action=action, target=target)
            return
        self.index += 1
        self._tank()

    def _tank(self):
        if self.index == len(self.order):
            self.state = "complete"
            self._record("complete")
            return
        slot = self.order[self.index]
        station = self.stations[self.index % len(self.stations)]
        self.state = "running"
        self.station_result = None
        self.pending = ([(action, slot) for action in self.pickup]
                        + [(action, station) for action in self.dropoff]
                        + [("process", station)])
        self._next()

    def start(self):
        if self.state != "idle":
            raise ValueError("Workflow already started.")
        self._tank()

    def set_obstacle(self, occupied):
        if occupied == self.blocked or self.state != "running":
            return
        self.blocked = occupied
        if occupied and self.active and self.active.action != "process":
            cmd = self.active
            self._record("stop", cancelled_id=cmd.id, tank=cmd.tank, loaded=self.loaded)
            self.pending.insert(0, (cmd.action, cmd.target))
            self.active = None
        if not occupied:
            self._record("path_clear")
            self._next()

    def complete(self, command_id, result="ok", *, observed_tank=None):
        cmd = self.active
        if not cmd or cmd.id != command_id:
            return False
        allowed = {"normal", "reject", "failed"} if cmd.action == "process" else {"ok", "failed"}
        if result not in allowed:
            raise ValueError(f"Invalid result for {cmd.action}: {result}")
        if result == "ok" and cmd.action == "align_pickup" and self.station_result is not None:
            if observed_tank is None:
                raise ValueError("The station pickup requires confirmation of the observed IBC ID.")
            if observed_tank != cmd.tank:
                self.active = None
                self.state = "fault"
                self._record("fault", reason="unexpected_tank", expected=cmd.tank, observed=observed_tank)
                return True
        self.active = None
        self._record("result", id=cmd.id, result=result)
        if result == "failed":
            self.state = "fault"
            self._record("fault", action=cmd.action, loaded=self.loaded)
            return True
        if cmd.action == "lift":
            self.loaded = True
        elif cmd.action == "lower":
            self.loaded = False
        if cmd.action == "process":
            self.station_result = result
            destination = cmd.tank if result == "normal" else self.reject_target
            self.pending = ([(action, cmd.target) for action in self.pickup]
                            + [(action, destination) for action in self.dropoff])
        if cmd.action == "withdraw_forks" and self.station_result is not None and not self.pending:
            event = "returned_to_storage" if self.station_result == "normal" else "reject_handoff_complete"
            self._record(event, tank=cmd.tank, target=cmd.target)
        self._next()
        return True


def demo():
    slots = ("North_1", "North_2", "North_3", "South_1", "South_2", "South_3")
    work = Workflow(slots, ("A", "B"), "RejectHandoff")
    work.start()
    interrupted = False
    while work.active:
        cmd = work.active
        if cmd.action == "drive" and work.loaded and not interrupted:
            interrupted = True
            work.set_obstacle(True)
            assert work.active is None and work.loaded
            assert not work.complete(cmd.id)
            work.set_obstacle(False)
            assert work.active.id != cmd.id
            continue
        result = ("reject" if cmd.tank == "North_2" else "normal") if cmd.action == "process" else "ok"
        observed = cmd.tank if cmd.action == "align_pickup" and work.station_result else None
        work.complete(cmd.id, result, observed_tank=observed)
    assert work.state == "complete" and not work.loaded
    for entry in work.log:
        print(json.dumps(entry, ensure_ascii=False))


if __name__ == "__main__":
    demo()

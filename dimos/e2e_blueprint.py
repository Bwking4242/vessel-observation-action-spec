"""End-to-end: VesselInterlock inside a real dimOS blueprint, messages over real dimOS streams.

Planner --cmd_vel_in--> VesselInterlock --cmd_vel--> Robot
OdomSource --odom--------^
Each module runs in a dimOS worker process; the coordinator wires ports by name and type.
"""
import json, sys, threading, time
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from vessel_interlock_dimos import VesselInterlock


class OdomSource(Module):
    odom: Out[PoseStamped]
    _running = False
    _step = 0

    @rpc
    def start(self) -> None:
        super().start()
        self._odom_halt = threading.Event(); self._odom_paused = threading.Event()
        threading.Thread(target=self._odom_loop, daemon=True).start()

    def _odom_loop(self) -> None:
        while not self._odom_halt.wait(0.05):          # 20 Hz, like the Go2's ~18.7 Hz
            if not self._odom_paused.is_set():
                self._step += 1
                self.odom.publish(PoseStamped(ts=time.time(), frame_id="world",
                                              position=[0.01 * self._step, 0.0, 0.0]))

    @rpc
    def pause(self, on: bool) -> None:
        (self._odom_paused.set if on else self._odom_paused.clear)()

    @rpc
    def stop(self) -> None:
        self._odom_halt.set(); super().stop()


class Planner(Module):
    cmd_vel_in: Out[Twist]

    @rpc
    def send(self, vx: float) -> None:
        self.cmd_vel_in.publish(Twist(linear=Vector3(vx, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.0)))


class Robot(Module):
    cmd_vel: In[Twist]
    _got: list = []

    @rpc
    def start(self) -> None:
        super().start(); self._got = []
        self.cmd_vel.subscribe(lambda t: self._got.append(float(t.linear.x)))

    @rpc
    def received(self) -> list:
        return list(self._got)

    @rpc
    def clear(self) -> None:
        self._got = []


def phase(planner, robot, vx, n=20, gap=0.05):
    robot.clear()
    for _ in range(n):
        planner.send(vx); time.sleep(gap)
    time.sleep(0.3)
    return robot.received()


def main() -> None:
    bp = autoconnect(OdomSource.blueprint(), Planner.blueprint(),
                     VesselInterlock.blueprint(odom_watchdog_ms=150.0), Robot.blueprint())
    t0 = time.monotonic()
    coord = ModuleCoordinator.build(bp.global_config(viewer="none"))
    out = {"build_s": round(time.monotonic() - t0, 2)}
    try:
        odom, planner, robot, lock = (coord.get_instance(c) for c in (OdomSource, Planner, Robot, VesselInterlock))
        time.sleep(1.0)  # let odom flow
        ok = phase(planner, robot, 0.8)
        out["healthy"] = {"sent": 20, "received": len(ok), "nonzero": sum(1 for v in ok if v != 0.0),
                          "max_vx": max(ok) if ok else None}
        big = phase(planner, robot, 5.0)
        out["clamp"] = {"sent_vx": 5.0, "received": len(big), "max_vx": max(big) if big else None}
        odom.pause(True); time.sleep(0.4)          # odom silent > 150 ms
        dead = phase(planner, robot, 0.8)
        out["odom_lost"] = {"sent": 20, "received": len(dead), "nonzero": sum(1 for v in dead if v != 0.0)}
        odom.pause(False); time.sleep(0.5)
        back = phase(planner, robot, 0.8)
        out["recovered"] = {"sent": 20, "received": len(back), "nonzero": sum(1 for v in back if v != 0.0)}
        m = lock.get_metrics()
        out["interlock_metrics"] = {k: m.get(k) for k in ("cmd_total", "actions", "reason_counts", "odom_frames", "config")}
    finally:
        coord.stop()
    print(json.dumps(out, indent=1, default=str))
    json.dump(out, open("e2e_results.json", "w"), indent=1, default=str)


if __name__ == "__main__":
    main()

"""Deterministic EtherCAT/robot data simulator. No hardware I/O is performed."""
from dataclasses import dataclass
import random

@dataclass
class Axis:
    position: float = 0.0
    velocity: float = 0.0
    torque: float = 0.0
    current: float = 0.0
    statusword: int = 0x0637
    error_code: int = 0
    mode: int = 8
    mode_display: int = 8

class EtherCATSimulator:
    def __init__(self):
        self.rng = random.Random(42)
        self.cycle = 0
        self.state = "OP"
        self.axes = [Axis(position=i * 15.0) for i in range(6)]
        self.events = ["SIMULATION started; no hardware output", "EtherCAT master initialized"]

    def tick(self):
        self.cycle += 1
        for i, axis in enumerate(self.axes):
            axis.velocity = 2.0 + self.rng.uniform(-.3, .3)
            axis.position += axis.velocity * .01
            axis.torque = 4.0 + self.rng.uniform(-.5, .5)
            axis.current = 1.2 + self.rng.uniform(-.1, .1)
        return self.snapshot()

    def snapshot(self):
        return {"state": self.state, "wkc_expected": 6, "wkc_actual": 6,
                "dc": 1000000000 + self.rng.randint(-20, 20), "jitter": self.rng.uniform(0.12, .55),
                "axes": self.axes, "cycle": self.cycle}

    def scan(self):
        self.events.insert(0, "Simulated topology scan completed: 6 slaves")
        return [f"Slave {i}: CiA402 Servo Drive (SIM)" for i in range(1, 7)]

"""Autonomous field device. Each stop shows the next of three 120-degree stations."""
import math
from controller import Robot

table = Robot()
motor = table.getDevice("platter_index")
motor.setVelocity(.65)
step_ms = int(table.getBasicTimeStep())
index = 0
while table.step(step_ms) != -1:
    # Simulation cadence only: 21 s of dwell and about 4 s of motion/settling.
    requested = int(table.getTime() // 25)
    if requested != index:
        index = requested
        motor.setPosition(index * math.tau / 3)

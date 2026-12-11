#!/usr/bin/env python3
from homework_demo.PID_controller import run_PID_pub

if __name__ == "__main__":
    run_PID_pub(stopping_dist = 0.25, P = 0.05, dt = 0.1, vel_max = 0.7)
    
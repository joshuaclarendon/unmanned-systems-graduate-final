#!/usr/bin/env python3
from homework_demo.pid_node import run_PID_pub

if __name__ == "__main__":
    run_PID_pub(kd= 0.1, kp= 0.3, ki = 0, min_error = 0.1, dt = 0.1, vel_limit = 0.7)
    
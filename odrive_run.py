#!/usr/bin/env python
"""
Run ODrive S1:
- Connect
- (Optional) Apply config + calibrations
- Enter CLOSED_LOOP_CONTROL
- Run gentle sine motion in position mode
- Exit to IDLE cleanly
"""
import time
import math
import odrive
from odrive.enums import AxisState, ControlMode, InputMode
from odrive_config import apply_config, calibrate  # same folder import
from functions import follow_angle_pd
from serial_angles import iter_angles

# ------------ user toggles ------------
APPLY_CONFIG      = True       # True on first run or if hardware changes
RUN_CALIBRATIONS  = False      # True if motor/encoder need calibration

# Motion profile — gentle position sine
SINE_AMP   = 0    # turns (very small, safe)
SINE_FREQ  = 1    # Hz
SINE_TIME  = 30.0   # seconds

# Position safety window (in turns, relative to your zero)
POS_MIN, POS_MAX = -1.0, 1.0   # stops everything outside this range

# ------------ helpers ------------
def within_limits(axis):
    p = axis.pos_estimate
    return POS_MIN <= p <= POS_MAX

def clamp_pos(x):
    return max(POS_MIN, min(POS_MAX, x))

def sine_driver(axis,
                amp=0.1,         # turns
                freq=0.5,        # Hz
                duration=30.0,   # seconds
                rate_hz=200):    # command update rate
    """Position-based sine driver with safety limits."""
    dt   = 1.0 / rate_hz
    t0   = time.perf_counter()
    end  = t0 + duration if duration else float("inf")

    # Switch controller to position mode
    axis.controller.config.control_mode = ControlMode.POSITION_CONTROL
    axis.controller.config.input_mode   = InputMode.PASSTHROUGH

    start_pos = axis.pos_estimate  # current position as center

    print(f"Starting gentle position sine: ±{amp} turns around {start_pos:.3f}")

    while time.perf_counter() < end:
        t = time.perf_counter() - t0
        desired_pos = start_pos + amp * math.sin(2 * math.pi * freq * t)
        axis.controller.input_pos = clamp_pos(desired_pos)

        if not within_limits(axis):
            print("Boundary exceeded — stopping to IDLE.")
            axis.requested_state = AxisState.IDLE
            return

        time.sleep(dt)

    # Stop at end of motion
    axis.controller.input_pos = start_pos
    print("Sine motion finished — returning to center.")





# ------------ main ------------
def main():
    print("Connecting to ODrive…")
    odrv = odrive.find_any(timeout=30)
    if odrv is None:
        raise RuntimeError("No ODrive found")

    if APPLY_CONFIG:
        odrv = apply_config(odrv)

    axis = odrv.axis0

    if RUN_CALIBRATIONS:
        calibrate(axis)

    print("Entering CLOSED_LOOP_CONTROL…")
    axis.requested_state = AxisState.CLOSED_LOOP_CONTROL
    time.sleep(0.2)

    try:
        """
        sine_driver(axis,
                    amp=SINE_AMP,
                    freq=SINE_FREQ,
                    duration=SINE_TIME,
                    rate_hz=200)
        """
        follow_angle_pd(axis,
                        port="COM6",
                        Kp=0.8,  # start small
                        Kd=0.05,  # small damping
                        ref_reset_s=5.0,  # reset “starting coordinate” every 2 s
                        max_abs_tps=0.3,  # very slow
                        pos_min=-3.0,
                        pos_max=3.0,
                        rate_hz=400,
                        d_alpha=0.3,  # derivative filtering
                        print_hz=10)
    finally:
        print("Putting axis back to IDLE.")
        axis.requested_state = AxisState.IDLE

if __name__ == "__main__":
    main()

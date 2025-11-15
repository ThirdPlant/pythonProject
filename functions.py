import time, threading, sys
from odrive.enums import ControlMode, InputMode
from serial_angles import iter_angles  # reads degrees from COM port

def follow_angle_pd(axis,
                    port="COM6",
                    Kp=0.5,                 # proportional gain  [turns -> turns/s]
                    Kd=0.05,                # derivative gain    [turns/s -> turns/s]
                    ref_reset_s=3.0,        # reset reference to current angle every N seconds
                    max_abs_tps=0.30,       # velocity clamp     [turns/s]
                    pos_min=-3.0,           # hard position window [turns]
                    pos_max= 3.0,
                    rate_hz=400,            # control loop rate
                    d_alpha=0.2,            # 0..1, low-pass on derivative (higher = snappier)
                    print_hz=10):           # status print rate
    """
    PD controller (no integrator):
      e_turns = (angle_deg - ref_deg)/360
      v_cmd   = Kp * e_turns + Kd * d(e_turns)/dt
    Reference ref_deg is reset to the current angle every ref_reset_s seconds.
    """
    def clamp(v, lo, hi): return max(lo, min(hi, v))
    def unwrap_delta_deg(d):  # map difference to [-180, +180] deg
        return (d + 180.0) % 360.0 - 180.0

    # --- serial reader thread ---
    latest = {"deg": None, "t": None, "run": True}

    def _reader():
        try:
            for deg in iter_angles(port):
                if not latest["run"]:
                    break
                latest["deg"] = deg
                latest["t"]   = time.perf_counter()
        except Exception:
            pass
    threading.Thread(target=_reader, daemon=True).start()

    # ODrive setup
    axis.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
    axis.controller.config.input_mode   = InputMode.PASSTHROUGH
    try:
        if axis.controller.config.vel_limit < max_abs_tps:
            axis.controller.config.vel_limit = max_abs_tps * 1.05
    except Exception:
        pass
    axis.controller.input_vel = 0.0

    # state
    ref_deg = None
    last_ref = 0.0
    prev_deg = None
    prev_t   = None
    dps_filt = 0.0
    hold_pos = None
    eps = 0.01

    dt_loop   = 1.0 / rate_hz
    dt_print  = 1.0 / print_hz
    last_print = 0.0

    try:
        while True:
            now = time.perf_counter()
            ang = latest["deg"]
            t = latest["t"]
            """
            if ang is None or t is None:
                time.sleep(0.01)
                continue
"""
            #Un-comment this if the motor does not run:
            
            if ang is None or t is None: # If receiving no data
                axis.controller.input_vel = 0 # Stop that shi
                time.sleep(0.01)
                continue


            # initialize reference on first valid sample
            if ref_deg is None:
                ref_deg = ang
                last_ref = now
                prev_deg = ang
                prev_t   = t

            # derivative (deg/s) with unwrap + 1st-order low-pass
            if prev_deg is not None and t > prev_t:
                raw_dps = unwrap_delta_deg(ang - prev_deg) / (t - prev_t)
                dps_filt = d_alpha*raw_dps + (1.0 - d_alpha)*dps_filt
                prev_deg, prev_t = ang, t


            # periodic reference reset
            #if now - last_ref >= ref_reset_s:
            #    ref_deg = ang
            #    dps_filt = 0.0
            #    last_ref = now

            # PD control law in turns/s
            e_turns   = unwrap_delta_deg(ang - ref_deg) / 360.0
            de_dt_trn = dps_filt / 360.0
            v_cmd     = Kp * e_turns + Kd * de_dt_trn
            v_cmd     = clamp(v_cmd, -max_abs_tps, +max_abs_tps) # THE MAIN DETERMINER

            p = axis.pos_estimate

            # boundary-hold logic (stay at edges, resume when commanded inward)
            if hold_pos is not None:
                going_inward = (hold_pos >= pos_max - eps and v_cmd < 0) or \
                               (hold_pos <= pos_min + eps and v_cmd > 0)
                axis.controller.config.control_mode = ControlMode.POSITION_CONTROL
                axis.controller.input_pos = hold_pos
                if going_inward:
                    hold_pos = None
                    axis.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
                    axis.controller.input_vel = v_cmd
            else:
                if p >= pos_max - eps and v_cmd > 0:
                    hold_pos = pos_max; v_cmd = 0.0
                elif p <= pos_min + eps and v_cmd < 0:
                    hold_pos = pos_min; v_cmd = 0.0
                axis.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
                axis.controller.input_vel = v_cmd # Normal operation

            # single-line status
            if now - last_print >= dt_print:
                sys.stdout.write(
                    f"\rAngle {ang:8.3f}° | Ref {ref_deg:8.3f}° | e {e_turns:+7.4f} tr | d {dps_filt:+7.1f}°/s | v {v_cmd:+.3f} tr/s | Pos {p:+.3f} tr   "
                )
                sys.stdout.flush()
                last_print = now

            time.sleep(dt_loop)

    finally:
        try:
            axis.controller.input_vel = 0.0
        except Exception:
            pass
        latest["run"] = False

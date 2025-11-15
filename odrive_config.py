#!/usr/bin/env python
"""
ODrive S1 configuration helpers.
- apply_config(odrv): writes config, saves, reboots, and returns a fresh handle
- calibrate(axis): runs motor + encoder calibration
"""
import time
import math
import odrive
from odrive.enums import (
    MotorType, ControlMode, InputMode, AxisState,
    Protocol, EncoderId
)


# ---------- small util ----------
def wait_idle(axis, poll=0.1, timeout=30):
    t0 = time.monotonic()
    while axis.current_state != AxisState.IDLE:
        if time.monotonic() - t0 > timeout:
            raise TimeoutError("Axis did not return to IDLE in time")
        time.sleep(poll)


# ---------- main config ----------
def apply_config(odrv):
    """
    Apply a safe, general config for ODrive S1 axis0.
    Adjust values as needed for your setup.
    """
    # --- LOOP GAINS ---------------------------------------------------
    odrv.axis0.controller.config.pos_gain = 40.0
    odrv.axis0.controller.config.vel_gain = 0.5
    odrv.axis0.controller.config.vel_integrator_gain = 0.2

    # --- BUS & BRAKE RESISTOR ----------------------------------------
    odrv.config.dc_bus_overvoltage_trip_level = 27  # [V]
    odrv.config.dc_bus_undervoltage_trip_level = 23  # [V]
    odrv.config.dc_max_positive_current = math.inf  # [A]
    odrv.config.dc_max_negative_current = -math.inf  # [A]
    odrv.config.brake_resistor0.enable = True
    odrv.config.brake_resistor0.resistance = 2  # [Ω]

    # --- MOTOR --------------------------------------------------------
    # NOTE: Using the same object pathing as your current script.
    m_cfg = odrv.axis0.config.motor
    m_cfg.motor_type = MotorType.HIGH_CURRENT
    m_cfg.pole_pairs = 20
    m_cfg.torque_constant = 0.09188888888888888
    m_cfg.current_soft_max = 11  # [A]
    m_cfg.current_hard_max = 20  # [A]
    m_cfg.calibration_current = 10  # [A]
    m_cfg.resistance_calib_max_voltage = 2  # [V]

    # Motor-side lock-in (used during encoder calibration)
    odrv.axis0.config.calibration_lockin.current = 10  # [A]

    # Disable motor thermistor (enable if you have one)
    odrv.axis0.motor.motor_thermistor.config.enabled = False

    # --- CONTROLLER ---------------------------------------------------
    c_cfg = odrv.axis0.controller.config

    # Default to velocity control (you can switch to position later)
    c_cfg.control_mode = ControlMode.VELOCITY_CONTROL
    c_cfg.input_mode = InputMode.PASSTHROUGH

    c_cfg.vel_limit = 20  # [turn/s]
    c_cfg.vel_limit_tolerance = 1.2
    odrv.axis0.trap_traj.config.accel_limit = 20  # [turn/s^2]
    c_cfg.vel_ramp_rate = 10  # [turn/s^2]

    # Torque software limits (disabled)
    odrv.axis0.config.torque_soft_min = -math.inf
    odrv.axis0.config.torque_soft_max = math.inf

    # --- CAN (left at defaults here) ---------------------------------
    odrv.can.config.protocol = Protocol.SIMPLE
    odrv.can.config.baud_rate = 250_000
    can_cfg = odrv.axis0.config.can
    can_cfg.node_id = 0
    can_cfg.heartbeat_msg_rate_ms = 100
    can_cfg.encoder_msg_rate_ms = 10
    can_cfg.iq_msg_rate_ms = 10
    can_cfg.torques_msg_rate_ms = 10
    can_cfg.error_msg_rate_ms = 10
    can_cfg.temperature_msg_rate_ms = 10
    can_cfg.bus_voltage_msg_rate_ms = 10

    # --- WATCHDOG & ENCODERS -----------------------------------------
    odrv.axis0.config.enable_watchdog = False
    odrv.axis0.config.load_encoder = EncoderId.ONBOARD_ENCODER0
    odrv.axis0.config.commutation_encoder = EncoderId.ONBOARD_ENCODER0

    # (Optional) Endstops — comment in and set GPIOs if you have switches.
    # odrv.axis0.min_endstop.config.enabled = True
    # odrv.axis0.min_endstop.config.gpio_num = 4
    # odrv.axis0.min_endstop.config.is_active_high = False
    # odrv.axis0.min_endstop.config.debounce_ms = 5
    #
    # odrv.axis0.max_endstop.config.enabled = True
    # odrv.axis0.max_endstop.config.gpio_num = 5
    # odrv.axis0.max_endstop.config.is_active_high = False
    # odrv.axis0.max_endstop.config.debounce_ms = 5
    #
    # odrv.axis0.min_endstop.config.offset = 0.0  # if you home to MIN

    # --- SAVE & REBOOT ------------------------------------------------
    print("Saving configuration… (board will reboot)")
    try:
        odrv.save_configuration()
    except odrive.libodrive.DeviceLostException:
        # USB drops during reboot — this is expected
        pass

    # Reconnect after reboot
    odrv = odrive.find_any(timeout=30)
    if odrv is None:
        raise RuntimeError("ODrive did not reconnect after save/reboot")
    print("Reconnected.")
    return odrv


def calibrate(axis):
    """Run motor and encoder calibration."""
    print("Running motor calibration…")
    axis.requested_state = AxisState.MOTOR_CALIBRATION
    wait_idle(axis)

    print("Running encoder offset calibration…")
    axis.requested_state = AxisState.ENCODER_OFFSET_CALIBRATION
    wait_idle(axis)

    print("Calibration done.")

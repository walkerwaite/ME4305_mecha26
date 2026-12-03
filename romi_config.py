"""Hardware and experiment settings. Values are starting points, not tuning results."""

ENCODER_COUNTS_PER_REVOLUTION = 1440

# Sensor numbers 1..13, exactly as printed on the sensor PCB.
SENSOR_PINS = ("C5", "C0", "A6", "C4", "B1", "C3", "A0",
               "A7", "C2", "C1", "B0", "A4", "A1")
CHANNELS = tuple(range(1, 14))
# None asks at startup which printed end lies on Romi's LEFT. After verifying,
# set True for channel 1 on the left or False for channel 13 on the left.
CHANNEL_1_ON_LEFT = None
CTRL_PINS = ("B2", "H1")
ADC_TIMER = 6                 # TIM1/2 encoders, TIM3 PWM, TIM6 ADC only.
ADC_HZ = 5000                # 13 * 5000 = 65000 conversions/s.
ADC_SAMPLES = 10             # About 2 ms blocking acquisition per update.
CALIBRATION_BATCHES = 50
MIN_SPAN = 10.0              # ADC counts; verify against measured noise/contrast.
CALIBRATION_FILE = "line_calibration.json"


class Settings:
    # Same values are used by main.py, the MCU menus, and the PC collector.
    lab_stage = "step6"  # Replaced in each delivered stage folder.
    observer_feedback = True
    controller_kind = "discrete_pi"
    default_kp = 0.15
    default_ki = 3.0       # Continuous units V/rad; Step 6 converts internally.
    default_kff = 0.0
    test_setpoints = (2.0, 10.0)
    selected_motor = "left"
    test_duration_s = 5.0
    motor_log_period_ms = 100
    timing_tolerance_ms = 2.0  # Diagnostic count, NOT acceptance of a new Ts.
    test_surface = "UNRECORDED - set before floor tests"
    test_loading = "UNRECORDED - set before floor tests"
    encoder_counts_per_revolution = ENCODER_COUNTS_PER_REVOLUTION
    motor_period_ms = 20
    motor_priority = 2
    line_period_ms = 20
    line_priority = 1
    ui_period_ms = 0
    ui_priority = 0
    battery_voltage = 9.0     # Update to your measured battery reference.
    voltage_min = -6
    voltage_max = 6
    kp_max = 23       # V/(rad/s), entry bound only.
    ki_max = 230       # V/rad, entry bound only.
    kff_max = 23       # V/(rad/s), entry bound only.
    setpoint_max = 44 # rad/s
    preparation_min_ms = 300
    preparation_timeout_ms = 3000
    rest_velocity_limit = 0.22 # rad/s
    rest_samples_required = 10
    line_duration_s = 5.0
    line_max_duration_s = 5.0
    line_log_period_ms = 100  # Control remains 20 ms; log every fifth update.
    wheel_speed_max = 20 # rad/s
    correction_max = 4.4 # rad/s
    line_stale_ms = 100      # Stop if the outer task stops refreshing requests.
    line_gain_max = 0.44 # (rad/s)/mm, entry bound only.


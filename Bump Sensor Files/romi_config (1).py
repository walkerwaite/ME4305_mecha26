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

# Bump switches: Pololu #3673 (left, BMP0-2) and #3674 (right, BMP3-5).
# Active LOW (normally open to GND); the driver enables internal pull-ups.
# Matches "Romi Pinout Plan.xlsx": left bumper on the left morpho header (CN7),
# right bumper on the right morpho header (CN10), each a contiguous block.
# EXTI lines 10-15 are all distinct. EXTI13 is shared with PC13 (user button),
# which the plan marks "Don't use". Avoided: PC13/PC14/PC15, PA5 (plan
# "Don't use"), PB8/PB9/PC9 (IMU), PA2/PA3, PA11/PA12, PA13/PA14.
# Verify the index order by pressing each switch.
BUMP_PINS = ("C10", "C11", "C12",   # left:  CN7 pins 1, 2, 3   -> index 0, 1, 2 (GND: CN7-8)
             "B13", "B14", "B15")   # right: CN10 pins 30, 28, 26 -> index 3, 4, 5 (GND: CN10-20)
BUMP_DEBOUNCE_MS = 10               # Quiet time before a falling edge counts as a hit


class Settings:
    encoder_counts_per_revolution = ENCODER_COUNTS_PER_REVOLUTION
    motor_period_ms = 10
    motor_priority = 2
    line_period_ms = 20
    line_priority = 1
    ui_period_ms = 0
    ui_priority = 0
    samples_after_initial = 100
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
    line_duration_s = 10.0
    line_max_duration_s = 30.0
    line_log_period_ms = 100  # Control remains 20 ms; log every fifth update.
    wheel_speed_max = 20 # rad/s
    correction_max = 4.4 # rad/s
    line_stale_ms = 100      # Stop if the outer task stops refreshing requests.
    line_gain_max = 0.44 # (rad/s)/mm, entry bound only.

    # Wall-contact sequence (taskbump.py). Starting points, not tuning results.
    bump_period_ms = 10
    bump_priority = 2
    wheel_radius_m = 0.035     # Romi 70 mm wheels; measure yours
    track_width_m = 0.141      # Wheel contact spacing; verify on your chassis
    garage_speed = 4.0         # rad/s per wheel while driving at the wall
    garage_timeout_ms = 8000   # No contact within this time -> failed
    bump_stop_ms = 250         # Hold zero speed after contact
    backup_speed = 3.0         # rad/s per wheel, reversing
    backup_distance_m = 0.10
    turn_speed = 3.0           # rad/s per wheel, opposite directions
    turn_angle_deg = 90.0
    turn_direction = 1         # +1 turns left (CCW), -1 turns right, toward the line
    bump_phase_timeout_ms = 4000

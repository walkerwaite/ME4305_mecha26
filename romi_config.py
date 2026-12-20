"""Term-project final configuration settings, defined for the faster 
unofficial run of 55 seconds.
"""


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
ADC_SAMPLES = 8             # About 2 ms blocking acquisition per update.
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
    execution_profile = False  # Detailed stage timing; False for race-only runs.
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


# Bumper tuple order determines mask bits; no maneuver depends on left/right ID.
# PB13 uses EXTI13. PC13 is POLLED, never registered with ExtInt/pyb.Switch.
BUMP_PINS = ("B13", "B14", "B15", "C10", "C11", "C12")
IMU_CALIBRATION_FILE = "imu_calibration.json"


class RouteSettings:
    maneuver_period_ms = 40  # Retest 20 ms only after timing is verified.
    maneuver_priority = 1
    ui_period_ms = 0
    ui_priority = 0
    max_run_s = 240.0
    phase_timeout_s = 12.0
    capture_timeout_s = 8.0
    feedback_stale_ms = 100
    max_update_gap_ms = 150
    button_debounce_ms = 40
    restart_release_ms = 100
    pc13_active_level = 0       # Verify on your board; raw PC13, no EXTI.

    wheel_radius_m = 0.035      # Measure loaded rolling radius.
    track_width_m = 0.141       # Wheel contact-center spacing; retained reference.
    wheel_limit_rad_s = 10.5     # PROVISIONAL route cap, independent of PI +/-6 V.
    line_speed_rad_s = 4.5
    circle_line_speed_rad_s = 4.0
    garage_exit_line_speed_rad_s = 3.5  # Route following after garage-exit capture.
    slalom_speed_rad_s = 4.5
    capture_speed_rad_s = 3.0
    garage_speed_rad_s = 8.0
    reverse_speed_rad_s = 10.0
    cup_speed_rad_s = 9.0
    
    line_gain = 0.26  # P gain: (rad/s)/mm
    line_integral_gain = 0.28 # I gain: (rad/s)/(mm*s)
    line_integral_correction_limit = 1.2  # Maximum I contribution, rad/s

    
    line_correction_limit = 4.0
    yaw_gain = 2.0             # (wheel rad/s)/(chassis rad/s), PROVISIONAL.
    heading_gain = 4.0         # chassis yaw-rate request / heading error, 1/s.
    yaw_limit_rad_s = 3.0
    heading_tolerance_rad = 0.3
    yaw_settled_rad_s = 0.5
    turn_confirm_ms = 40
    white_weight_max = 0.05
    line_detect_weight = 0.10
    bar_weight_min = 0.25    
    bar_min_channels = 7      # >=7 of 13 black; tune from physical bars.
    feature_confirm_ms = 20
    white_clear_ms = 40
    unexpected_line_loss_ms = 300
    capture_confirm_ms = 120
    capture_center_mm = 6.0
    capture_heading_tolerance_rad = 0.75
    capture_min_distance_m = 0.005
    garage_contact_pause_ms = 100
    garage_release_ms = 40
    rest_velocity_limit = 0.22
    trace_capacity = 16        # Fixed ring: last 64 samples, 10 floats each.
    trace_period_ms = 200

    # REQUIRED PHYSICAL TUNING: distances measured from the references below.
    # A None refuses startup; it never silently substitutes guessed course sizes.
    initial_follow_distance_m = 0.4    # CP0 -> lane-change departure.
    lane_direction = -1                # +1 left, -1 right (CCW positive).
    lane_turnback_lateral_m = 0.14     # Signed lateral shift initiating turn-back.
    lane_capture_lateral_m = 0.08     # Minimum signed shift to accept NEW line.
    lane_depart_yaw_rad_s = 0.45
    garage_gap_min_travel_m = 0.8     # From completion of lane capture.
    garage_entry_advance_m = 0.17      # Provisional 10 cm; tune physically.
    garage_entry_turn_rad = -2       # Relative to heading just before white gap.
    garage_drive_max_m = 0.7          # Limit wall approach if bumper never fires.
    garage_backup_distance_m = 0.01    # Starting value from your bump draft; tune.
    garage_exit_turn_rad = 1.7        # Positive CCW, relative to wall approach.
    
    
    cup_bar_min_travel_m = 0.02        # From completion of garage exit capture.
    cup_advance_distance_m = 0.025      # Sensor-bar detection -> chassis turn point.
    cup_push_distance_m = 0.3         # After 90-degree CCW turn.
    
    # Signed turn relative to the heading used while pushing the cup.
    # Positive = CCW; negative = CW.
    cup_post_push_turn_rad = 0.35

    # Distance traveled backward after the post-push turn.
    cup_return_distance_m = 0.3

    # Signed yaw-rate request while rotating to search for the line.
    # Positive = CCW; negative = CW.
    cup_line_search_yaw_rad_s = -3
    
    loop_entry_distance_m = 0.45       # From cup line capture to loop reference.
    loop_direction = -1                # +1 CCW, -1 CW.
    loop_min_travel_m = 1.10         # Required travel after loop reference.
    loop_depart_heading_rad = -6.2831853     # Departure heading relative to loop entry.
    loop_heading_window_rad = 0.30
    loop_required_rotation_rad = 5.8  # Tuned minimum signed rotation; not a full 2*pi lap.
    circle_exit_distance_m = 0.125     # Straight departure before line acquisition.
    circle_acquire_max_distance_m = 0.4 # Additional line-search travel bound.
    finish_gap_min_travel_m = 1.5     # From completion of circle-exit capture.
    finish_turn_rad = -0.85  # Memo: 45 degrees clockwise.
    finish_reverse_distance_m = 0.36  # Memo: CP7 -> CP8; verify axle reference.
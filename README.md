# Romi Autonomous Course Firmware | ME 4305

**ME 4305 portfolio project page:** [Autonomous Romi Track Navigation](https://walkerwaite.github.io/ME4305_mecha26/)

Romi is a two-wheel robot programmed to navigate the ME 4305 course from checkpoint 0 (CP#0) to CP#8. A 13-channel reflectance array steers it along the black line. Where the route leaves the line, wheel encoders measure travel and a BNO055 inertial measurement unit (IMU) supplies heading and yaw rate. Front bumper contact notifies Romi when it has reached the garage wall.

## Setup and start

1. Use an STM32 Nucleo running MicroPython with the `pyb` module, `ADC.read_timed_multi`, and `ulab.numpy`. Install the course cooperative scheduler (`cotask.py`) and its dependencies on the board. The scheduler is required separately from the supplied firmware.
2. Copy the 15 application Python files listed in the file guide and both calibration files, `line_calibration.json` and `imu_calibration.json`, into the board directory containing `main.py`.
3. Check the wiring against the table below. The supplied line profile assumes sensor channel 1 is on the robot’s left. The IMU profile assumes a flat, Z-up mount at I²C address `0x28`. For a different sensor installation, calibrate that robot and save matching profiles. Startup loads and validates both files with the motors disabled.
4. Reset the board. Place Romi at CP#0, stationary, with the array over the ordinary starting line and all bumpers released. Press the blue Nucleo user button once to start untethered, or send `r` over USB serial. Each motor checks for rest before the maneuver task accepts the starting line.
5. After a finish or stop, return Romi to CP#0. Leave the bumpers clear for at least 100 ms, then press the button again or send a fresh `r`.

| Hardware | Firmware assignment |
|---|---|
| Left motor and encoder | PWM PB5 (TIM3 CH2), direction PC7, sleep PC6. Encoder PA8/PA9 (TIM1). |
| Right motor and encoder | PWM PB4 (TIM3 CH1), direction PB10, sleep PC8. Encoder PA15/PB3 (TIM2). |
| Reflectance array | Pins in PCB channel order are listed in `romi_config.py` under `SENSOR_PINS`. Emitter controls PB2/PH1. TIM6 triggers acquisition at 5 kHz, eight samples per channel. |
| BNO055 | I²C1 on PB8/PB9, reset PC9. |
| Bumpers and start button | Six bumper interrupt inputs on PB13–PB15 and PC10–PC12. The active-low start button on PC13 is polled. |

## Romi navigation

| Course segment | Trigger and action |
|---|---|
| Lane change | After 0.40 m on the starting line, steer right. Confirm white space between lanes, estimate lateral travel from the encoders and IMU heading, then align with the original heading and capture the next line. |
| Garage | Once at least 0.80 m has passed since lane capture, a confirmed white or unclassified reading starts entry. Advance 0.17 m, turn toward the garage and drive to bumper contact. Contact disables both drivers. Once the wheels settle, back away, wait for bumper release, turn left and reacquire the line. |
| Cup | A wide black bar after the garage triggers the maneuver. Advance, turn left 90°, push forward 0.30 m, turn another 0.35 rad counterclockwise, then reverse 0.30 m. Rotate clockwise until the array finds the line. |
| Loop and slalom | Follow the clockwise loop. Exit when accumulated rotation reaches 5.8 rad, travel from the loop reference reaches 1.10 m, and heading is within 0.30 rad of the departure target. Drive straight off the loop and capture the slalom line. |
| Reverse finish | After at least 1.50 m on the final leg, readings of either `WHITE` or `UNKNOWN` count toward finish-gap confirmation. Switching between the two keeps the 20 ms confirmation timer running. Once the gap is confirmed, turn 0.85 rad clockwise relative to the last valid line heading. Reverse 0.36 m by encoder travel, then disable the motors. |

## Firmware file guide

| Files | Role |
|---|---|
| `main.py`, `race_shared.py` | Initialize hardware, supervise starts and stops, and share wheel requests, feedback and route state between tasks. |
| `taskmaneuver.py`, `romi_config.py` | Implement the route state machine and define wiring, gains, thresholds, distances and task periods. The maneuver task runs at a nominal 40 ms. During line following, it converts the line centroid error in millimeters into a bounded PI steering correction and splits that correction between the wheel-speed requests. |
| `taskmotor.py`, `observer.py`, `closedloop.py` | Run one higher-priority task per wheel at a nominal 20 ms. Each task compares requested speed with its observer estimate and uses a discrete PI controller to command motor voltage. The route caps wheel requests at 10.5 rad/s and the controller limits voltage to ±6 V. |
| `motordriver.py`, `encoder.py` | Apply PWM and direction and read the quadrature encoders (1,440 counts per wheel revolution). |
| `linesensor.py`, `line_calibration.py`, `imudriver.py`, `imu_calibration.py` | Acquire line and IMU measurements and handle their saved calibration profiles. |
| `bumpsensor.py`, `taskuser.py` | Handle bumper interrupts, the start button and USB commands. The USB task runs at the lowest priority. |

The board’s supplied `boot.py` is a standard startup template with its configuration examples commented out. The route runs from `main.py`. The generic `README.txt` and Windows USB driver file `pybcdc.inf` are host support files and can be omitted from the board deployment.

## Stops and diagnostics

Bumper contact aborts a run during preparation, line following, lane change, loop exit or reverse finish. Garage entry treats contact as the signal to back out. Garage exit and the cup maneuver ignore new bumper edges. USB stop remains available in every maneuver.

| USB key | Action |
|---|---|
| `h` | Show command help. |
| `r` | Start a new run from idle. |
| `s` / `e` | Stop and wait for a restart / disable the drivers and exit to the MicroPython prompt. |
| `d` | After a run, print the last 16 maneuver trace samples, recorded at 200 ms intervals. |
| `p` | After a run, print motor timing and the scheduler profile if memory permits. To include sensor and observer execution times, set `Settings.execution_profile = True` before the run. |

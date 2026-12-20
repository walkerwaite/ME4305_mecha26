"""Term-project route application; preserve your Lab 0x09 checkpoint separately.

Hardware: same motor/encoder/ADC pins as Lab 0x09; BNO055 I2C1 PB8/PB9,
reset PC9. Bump EXTI10..15; PC13 is polled only. No USB required to start.
Retain your board's cotask.py and the saved line/IMU JSON calibration files.
"""
from pyb import Pin
Pin(Pin.cpu.C8, Pin.OUT_PP, value=0)
Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)

import gc
gc.collect()

# Compile the large maneuver module before other application imports.
print("Before maneuver import:", gc.mem_free())
from taskmaneuver import TaskManeuver, validate_route
gc.collect()
print("After maneuver import:", gc.mem_free())

from pyb import Timer, I2C
from time import ticks_ms, ticks_diff, sleep_ms

import cotask
import romi_config as cfg
from encoder import Encoder
from motordriver import MotorDriver
gc.collect()

from linesensor import LineSensor
from imudriver import BNO055
from line_calibration import load_calibration
from imu_calibration import load_calibration as load_imu_calibration
gc.collect()

from race_shared import RaceRun, CONTROL_FAULT, BUMP_ABORT, USER_STOP
from bumpsensor import BumpSensors
from taskmotor import TaskMotor
from taskuser import TaskUser, StartButton

gc.collect()
print("After all imports:", gc.mem_free())

def wait_for_start(ui, button, bumps, route, trace=None, tasks=None, diagnostics=None):
    """Scheduler is NOT running here. Motors remain disabled until new prep.
    A held bumper or held PC13 cannot cause automatic restart after a stop.
    """
    button.reset()
    clear_since = None
    # Discard input already buffered at shutdown; require a NEW USB r.
    # Bound the drain; if more exists it is handled as discard-only below.
    draining = True
    while not ui.exit_requested:
        now = ticks_ms()
        if draining:
            if ui.usb.any():
                ui.usb.recv(ui.buf, timeout=0)
                sleep_ms(5)
                continue
            draining = False
        if bumps.pressed():
            clear_since = None
        elif clear_since is None:
            clear_since = now
        ready = clear_since is not None and ticks_diff(now, clear_since) >= route.restart_release_ms
        press = button.poll()
        command = ui.command(idle=True)
        if command == 100 and trace is not None and ui.usb.isconnected():
            try:
                trace.dump()
            except MemoryError:
                gc.collect()
                print('Trace unavailable: insufficient heap. Restart still enabled.')
        elif command == 112 and tasks is not None and ui.usb.isconnected():
            try:
                print("Free memory before GC:", gc.mem_free())
                gc.collect()
                print("Free memory after GC:", gc.mem_free())
                # Report compact diagnostics before allocating the full table.
                print('Left/right timing (n, mean_ms, min_ms, max_ms, outside):', ui.r.timing)
                if diagnostics is not None:
                    print('Detailed execution (n, mean_ms, max_ms):')
                    for name, row in diagnostics:
                        n, total, maximum = row
                        if n:
                            print(name, n, total / (1000*n), maximum / 1000)
                        else:
                            print(name, 'no samples')
                gc.collect()
                print(tasks.profile())
            except MemoryError:
                # A diagnostic failure must not exit the idle/restart loop.
                gc.collect()
                print('Task profile unavailable: insufficient heap. Restart still enabled.')
        if ready and (press or command == 114) and not ui.exit_requested:
            return True
        sleep_ms(5)
    return False


def main():
    left_sleep = Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    right_sleep = Pin(Pin.cpu.C8, Pin.OUT_PP, value=0)
    sensor = bumps = pwm = None
    left = right = None
    left_task = right_task = maneuver = tasks = owners = None
    try:
        motor_s, route = cfg.Settings(), cfg.RouteSettings()
        pwm = Timer(3, freq=20000)
        left = MotorDriver(Pin.cpu.B5, Pin.cpu.C7, Pin.cpu.C6, pwm, 2)
        right = MotorDriver(Pin.cpu.B4, Pin.cpu.B10, Pin.cpu.C8, pwm, 1)
        le = Encoder(1, Pin.cpu.A8, Pin.cpu.A9, motor_s.encoder_counts_per_revolution)
        re = Encoder(2, Pin.cpu.A15, Pin.cpu.B3, motor_s.encoder_counts_per_revolution)
        run = RaceRun()
        bumps = BumpSensors(cfg.BUMP_PINS, run, left_sleep, right_sleep)
        ui, button = TaskUser(run, bumps), StartButton(route)
        sensor = LineSensor()
        sensor.apply_calibration(load_calibration(cfg.CALIBRATION_FILE, cfg.CHANNELS, cfg.MIN_SPAN))
        rst = Pin(Pin.cpu.C9, Pin.OUT_OD, value=0)
        sleep_ms(5)
        rst.high()
        i2c = I2C(1, I2C.CONTROLLER, baudrate=100000)
        imu = BNO055(i2c, reset_pin=rst)
        # Autonomous startup: validate/load existing profiles, never ask for USB input.
        cal = load_imu_calibration(cfg.IMU_CALIBRATION_FILE, imu)
        imu.set_calibration(cal['offsets'])
        del cal
        gc.collect()
        ui.say(b'Calibrations loaded. Place Romi at CP0.\r\n')
        ui.say(ui.HELP)
        trace = diagnostics = None
        while wait_for_start(ui, button, bumps, route, trace, tasks, diagnostics):
            try:
                validate_route(route)
            except ValueError as error:
                ui.say(('Start refused: '+str(error)+'\r\n').encode())
                continue
            # Release prior scheduler/generators before allocating the next run.
            left_task = right_task = maneuver = tasks = owners = trace = diagnostics = None
            sensor.last_read_us = sensor.max_read_us = 0
            cotask.task_list = cotask.TaskList()
            gc.collect()
            run.reset()
            if not bumps.arm_run():
                bumps.idle()
                continue
            try:
                left_task = TaskMotor(le, left, left_sleep, run, bumps, motor_s, 0)
                right_task = TaskMotor(re, right, right_sleep, run, bumps, motor_s, 1)
                maneuver = TaskManeuver(sensor, imu, bumps, run, route, motor_s)
                tasks = cotask.task_list
                owners = ((right_task, 'Right Motor', motor_s.motor_priority, motor_s.motor_period_ms),
                          (left_task, 'Left Motor', motor_s.motor_priority, motor_s.motor_period_ms),
                          (maneuver, 'Maneuver', route.maneuver_priority, route.maneuver_period_ms),
                          (ui, 'User', route.ui_priority, route.ui_period_ms))
                for owner, name, priority, period in owners:
                    tasks.append(cotask.Task(owner.run(), name=name, priority=priority,
                                             period=period, profile=True))
                gc.collect()
                while not run.abort_requested and not run.run_complete:
                    tasks.pri_sched()
            except Exception as error:
                run.fault = str(error)
                bumps.abort(CONTROL_FAULT)
            finally:
                # Stop hardware BEFORE output, allocation, or waiting for PC13.
                left_sleep.low()
                right_sleep.low()
                for task in (left_task, right_task):
                    if task is not None:
                        task.shutdown()
                run.active = run.running = False
                bumps.idle()
            if maneuver is not None:
                trace = maneuver.trace
            if motor_s.execution_profile and maneuver is not None and left_task is not None and right_task is not None:
                rows = maneuver.measure_timing
                diagnostics = (('IMU burst', rows[0]),
                               ('ADC + averaging', rows[1]),
                               ('Line features + classification', rows[2]),
                               ('Complete measure', rows[3]),
                               ('Left observer update', left_task.observer_timing),
                               ('Right observer update', right_task.observer_timing))
            if run.abort_requested:
                run.status = 'aborted'
                run.reason = ('bumper' if run.abort_code == BUMP_ABORT else
                              'user stop' if run.abort_code == USER_STOP else run.fault or 'exit')
            else:
                run.status, run.reason = 'complete', 'CP8 reached'
            ui.say(('Run '+run.status+': '+run.reason+'. Return to CP0 for a new start.\r\n').encode())
        ui.say(b'Exited. Both drivers disabled.\r\n')
    finally:
        left_sleep.low()
        right_sleep.low()
        if left is not None:
            left.disable()
        if right is not None:
            right.disable()
        if bumps is not None:
            bumps.close()
        if sensor is not None:
            sensor.close()
        if pwm is not None:
            pwm.deinit()


if __name__ == '__main__':
    main()
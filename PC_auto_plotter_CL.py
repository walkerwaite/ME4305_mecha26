"""Run the selected Lab 9 stage's paired wheel tests and plot responses.

Close PuTTY and start the revised Romi firmware before running this script.
Dependencies: pyserial and matplotlib. Output files go to the results folder beside this script.
"""

import os
from datetime import datetime
from decimal import Decimal
from math import isfinite, isclose
from time import monotonic
from matplotlib import pyplot
from serial import Serial, SerialException
from serial.tools import list_ports
import romi_config as cfg

# Set this to Romi's current VCP
SERIAL_PORT = "COM3"
BAUDRATE = 115200
SERIAL_TIMEOUT = 0.25
PROMPT_TIMEOUT = 10.0
FIRST_RESPONSE_TIMEOUT = 30.0
BETWEEN_LINES_TIMEOUT = 5.0
VERBOSE_SERIAL = False
OUTPUT_DIRECTORY = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

# Tune the shared defaults in romi_config.py (copy that file to PC and MCU).
TEST_SETPOINTS = cfg.Settings.test_setpoints
RECORD_MOTOR = cfg.Settings.selected_motor
DURATION_S = cfg.Settings.test_duration_s


LINE_ENDING = "\r\n"
EXPECTED_HEADERS = ("time_ms", "position_rad", "setpoint_rad_per_s",
                    "velocity_rad_per_s", "voltage_command_V", "estimated_velocity_rad_per_s")
SELECTED_HEADERS = EXPECTED_HEADERS



class FirmwareStoppedError(RuntimeError):
    """The MCU explicitly reported an aborted/failed test or shutdown."""


def decimal_text(value):
    """Encode decimal numbers without e/E, which the MCU treats as exit."""
    text = format(Decimal(str(value)), "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    if len(text) > 64:
        raise ValueError("Numeric entry exceeds the MCU's 64-character buffer")
    return text or "0"


def resolve_serial_port():
    if SERIAL_PORT:
        return SERIAL_PORT
    ports = list(list_ports.comports())
    usb_ports = [port for port in ports if port.vid is not None]
    candidates = usb_ports if usb_ports else ports
    if len(candidates) == 1:
        return candidates[0].device
    available = ", ".join(
        "{} ({})".format(port.device, port.description) for port in ports)
    raise ValueError("Set SERIAL_PORT to Romi's VCP. Available ports: "
                     + (available or "none"))


def validate_gains(kp, ki, kff):
    for value, bound in ((kp, cfg.Settings.kp_max),
                         (ki, cfg.Settings.ki_max),
                         (kff, cfg.Settings.kff_max)):
        if not isfinite(value) or not 0 <= value < bound:
            raise ValueError("Gain outside firmware entry range")
        decimal_text(value)
    if kp == 0 and ki == 0:
        raise ValueError("At least one feedback gain must be positive")


def check_firmware_status(text):
    if ("Test aborted" in text or "Test failed" in text
            or "Exiting Program" in text):
        raise FirmwareStoppedError(text.strip())
    if "Invalid entry:" in text or "Value not changed" in text:
        raise ValueError("Firmware rejected the configuration: " + text.strip())


def wait_for_text(ser, expected, timeout=PROMPT_TIMEOUT):
    """Read bounded chunks until a prompt, including prompts without newlines."""
    deadline = monotonic() + timeout
    text = ""
    while monotonic() < deadline:
        byte = ser.read(1)
        if not byte:
            continue
        text += byte.decode("utf-8", errors="replace")
        check_firmware_status(text)
        if expected in text:
            if VERBOSE_SERIAL:
                print("Serial message: " + text.strip())
            return text
        if len(text) > 8192:
            text = text[-4096:]

    # Timeout Error checks
    raise TimeoutError(
        "Did not receive prompt: {!r}\n"
        "Received while waiting: {!r}".format(expected, text))


def read_line_until(ser, deadline):
    """Accumulate a full line across short serial read timeouts."""
    buffer = bytearray()
    while monotonic() < deadline:
        byte = ser.read(1)
        if not byte:
            continue
        buffer.extend(byte)
        if byte == b"\n":
            return buffer.decode("utf-8", errors="replace").rstrip("\r\n")
        if len(buffer) > 4096:
            raise ValueError("Received an unexpectedly long serial line")
    raise TimeoutError("Timed out waiting for a complete serial line; partial: {!r}".format(buffer.decode("utf-8", errors="replace")))


def send_command(ser, command):
    # One byte, no line ending.
    ser.write(command.encode("ascii"))
    ser.flush()


def send_number(ser, value, acknowledgement):
    ser.write((decimal_text(value) + LINE_ENDING).encode("ascii"))
    ser.flush()
    wait_for_text(ser, acknowledgement)
    reply = read_line_until(ser, monotonic() + PROMPT_TIMEOUT)
    try:
        confirmed = float(reply.strip())
    except ValueError as error:
        raise ValueError("Invalid numeric acknowledgement: " + reply) from error
    if not isfinite(confirmed) or not isclose(
            confirmed, value, rel_tol=1e-5, abs_tol=1e-8):
        raise ValueError("Acknowledged value differs from requested value")
    wait_for_text(ser, ">: ")
    return confirmed


def configure_gains(ser, kp, ki, kff, target="both"):
    """Call inside the gain menu; update and acknowledge the chosen wheel bank."""
    validate_gains(kp, ki, kff)
    send_command(ser, {"both": "a", "left": "1", "right": "2"}[target])
    wait_for_text(ser, "Gain target: " + target)
    wait_for_text(ser, ">: ")
    values = []
    for command, prompt, ack, value in (
            ("p", "Enter proportional gain Kp: ", "KP set to ", kp),
            ("i", "Enter integral gain Ki: ", "KI set to ", ki),
            ("f", "Enter feedforward gain Kff: ", "KFF set to ", kff)):
        send_command(ser, command)
        wait_for_text(ser, prompt)
        values.append(send_number(ser, value, ack))
    return tuple(values)


def send_paired_test_request(ser, setpoint):
    send_command(ser, "k")
    wait_for_text(ser, "Select p/i/f for gains or v for setpoint velocity:")
    configure_gains(ser, cfg.Settings.default_kp, cfg.Settings.default_ki,
                    cfg.Settings.default_kff, "both")
    send_command(ser, "v")
    wait_for_text(ser, "Enter setpoint velocity [rad/s]: ")
    send_number(ser, setpoint, "Velocity set to ")
    send_command(ser, "t")
    wait_for_text(ser, "Enter run duration [s]: ")
    send_number(ser, DURATION_S, "duration set to ")
    send_command(ser, "l" if RECORD_MOTOR == "left" else "r")


def collect_dataset(ser, expected_headers=EXPECTED_HEADERS, paired=False):
    """Return the actual MCU configuration, raw header, and all paired columns."""
    metadata, descriptive_header = {}, []
    columns = [[] for _ in expected_headers]
    headers = None
    header_started = header_finished = False
    started = last_line = monotonic()

    while True:
        deadline = (started + FIRST_RESPONSE_TIMEOUT if headers is None
                    else last_line + BETWEEN_LINES_TIMEOUT)
        line = read_line_until(ser, deadline).strip()
        last_line = monotonic()
        check_firmware_status(line)
        if not line:
            continue

        if line == "# BEGIN TEST":
            if header_started or headers is not None:
                raise ValueError("Unexpected second dataset header")
            header_started = True
            descriptive_header.append(line)
            continue

        if line.startswith("#"):
            if not header_started or headers is not None:
                raise ValueError("Metadata is out of order")
            descriptive_header.append(line)
            if line == "# END HEADER":
                header_finished = True
            elif ":" in line:
                key, value = line[1:].split(":", 1)
                metadata[key.strip()] = value.strip()
            if VERBOSE_SERIAL:
                print("Serial message: " + line)
            continue

        if line == "End of data":
            if headers is None:
                raise ValueError("Completion marker arrived before CSV columns")
            break

        if headers is None:
            fields = tuple(field.strip() for field in line.split(","))
            if fields == expected_headers:
                if not header_finished:
                    raise ValueError("Descriptive header was not completed")
                headers = fields
            elif VERBOSE_SERIAL:
                print("Serial message: " + line)
            continue

        fields = line.split(",")
        if len(fields) != len(headers):
            raise ValueError("Malformed response row: " + line)
        try:
            values = [float(field.strip()) for field in fields]
        except ValueError as error:
            raise ValueError("Non-numeric response row: " + line) from error
        if not all(isfinite(value) or (paired and i == 1 and value != value)
                   for i, value in enumerate(values)):
            raise ValueError("Nonfinite response data")
        for column, value in zip(columns, values):
            column.append(value)

    if metadata.get("status") != "complete":
        raise ValueError("Dataset does not report successful completion")
    if "expected_samples" not in metadata:
        raise ValueError("Missing configuration field: expected_samples")
    expected_count = int(metadata["expected_samples"])
    if len(columns[0]) != expected_count or not columns[0]:
        raise ValueError("Incomplete response: received {} of {} samples".format(
            len(columns[0]), expected_count))
    if any(later <= earlier for earlier, later in zip(columns[0], columns[0][1:])):
        raise ValueError("Sample timestamps are not strictly increasing")

    return metadata, descriptive_header, headers, columns


def filename_number_label(value):
    return ("neg" if value < 0 else "pos") + decimal_text(abs(value)).replace(".", "p")


def send_safe_exit(ser):
    try:
        send_command(ser, "e")
    except (SerialException, OSError):
        pass

def terminate(ser, filename, timeout=15.0):
    # Request exit without a line ending.
    send_command(ser, "e")

    deadline = monotonic() + timeout
    lines = []
    started = False

    try:
        while True:
            line = read_line_until(ser, deadline)

            if "Task profile unavailable" in line:
                raise ValueError(line)

            # Ignore shutdown messages before the profile.
            if line.strip() == "Task Profile:":
                started = True

            if started:
                lines.append(line)
                # The bottom border marks the complete table.
                if line.lstrip().startswith("└"):
                    break

        # UTF-8 preserves the table borders; "x" prevents overwriting.
        with open(filename, "x", encoding="utf-8") as file:
            file.write("\n".join(lines) + "\n")

    except (KeyboardInterrupt, SerialException,
            TimeoutError, ValueError, OSError) as error:
        print("Firmware exit requested; profile not saved: {}".format(
            str(error) or "capture interrupted"))
        return False

    print("Saved scheduler profile to " + filename)
    return True

def validate_configuration(metadata, columns, setpoint):
    s = cfg.Settings
    expected = {'lab_stage': s.lab_stage, 'control_structure': s.controller_kind,
                'feedback_source': 'observer' if s.observer_feedback else 'encoder',
                'loop_type': 'straight', 'velocity_unit': 'rad/s', 'selected_motor': RECORD_MOTOR}
    for key, value in expected.items():
        if metadata.get(key) != value:
            raise ValueError('PC/MCU configuration mismatch: ' + key)
    values = {'motor_period_ms': s.motor_period_ms, 'duration_s': DURATION_S,
              'battery_voltage_V': s.battery_voltage, 'voltage_min_V': s.voltage_min,
              'voltage_max_V': s.voltage_max, 'base_rad_per_s': setpoint}
    for side in ('left', 'right'):
        for name, value in (('K_P', s.default_kp), ('K_I', s.default_ki), ('K_FF', s.default_kff)):
            values[side + '_' + name] = value
    for key, value in values.items():
        if not isclose(float(metadata[key]), value, rel_tol=1e-5, abs_tol=1e-6):
            raise ValueError('PC/MCU configuration mismatch: ' + key)
    for idx in (2,):
        if any(not isclose(v, setpoint, rel_tol=1e-5, abs_tol=1e-6) for v in columns[idx]):
            raise ValueError('Unequal or changing wheel setpoints')
    for idx in (4,):
        if any(v < s.voltage_min-1e-5 or v > s.voltage_max+1e-5 for v in columns[idx]):
            raise ValueError('Command outside recorded voltage limits')


def save_csv(filename, description, headers, columns):
    with open(filename, 'x', encoding='utf-8') as f:
        for line in description:
            f.write(line + '\n')
        f.write(','.join(headers) + '\n')
        for row in zip(*columns):
            f.write(','.join(format(v, '.12g') for v in row) + '\n')


def selected_data(columns):
    # Firmware already records only the requested wheel.
    return columns


def save_plot(filename, metadata, columns):
    time_ms, _, sp, measured, voltage, estimated = columns
    t = [v/1000 for v in time_ms]
    fig, axes = pyplot.subplots(2, 1, sharex=True, figsize=(10, 7))
    axes[0].plot(t, measured, label='Encoder finite difference')
    axes[0].plot(t, estimated, label='Observer estimate')
    axes[0].plot(t, sp, 'k--', label='Setpoint')
    axes[0].set_ylabel('Wheel velocity [rad/s]')
    axes[0].legend()
    axes[1].plot(t, voltage, label='Applied voltage command')
    for limit in ('voltage_min_V', 'voltage_max_V'):
        axes[1].axhline(float(metadata[limit]), color='k', linestyle='--', linewidth=.8)
    axes[1].set(xlabel='Motor sample time [s]', ylabel='Voltage [V]')
    axes[1].legend()
    for ax in axes:
        ax.grid(alpha=.3)
    fig.suptitle('{}: {} motor; feedback={}\nKp={}, Ki={}, Kff={}; setpoint={} rad/s'.format(
        metadata['lab_stage'], RECORD_MOTOR, metadata['feedback_source'],
        metadata[RECORD_MOTOR+'_K_P'], metadata[RECORD_MOTOR+'_K_I'],
        metadata[RECORD_MOTOR+'_K_FF'], metadata['base_rad_per_s']))
    fig.tight_layout()
    with open(filename, 'xb') as f:
        fig.savefig(f, format='png', dpi=180)
    pyplot.close(fig)


def main():
    if RECORD_MOTOR not in ('left', 'right'):
        raise ValueError('Select left or right motor in romi_config')
    validate_gains(cfg.Settings.default_kp, cfg.Settings.default_ki, cfg.Settings.default_kff)
    if not TEST_SETPOINTS or any(not 0 < v < cfg.Settings.wheel_speed_max for v in TEST_SETPOINTS):
        raise ValueError('Setpoints must be inside the forward wheel-speed range')
    if not 0 < DURATION_S <= cfg.Settings.line_max_duration_s:
        raise ValueError('Invalid test duration')
    os.makedirs(OUTPUT_DIRECTORY, exist_ok=True)
    stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f')
    port = resolve_serial_port()
    print('Paired runs: {}; stage {}; log {}'.format(TEST_SETPOINTS, cfg.Settings.lab_stage, RECORD_MOTOR))
    print('Complete MCU startup first (m for motor-only), then close PuTTY.')
    with Serial(port, baudrate=BAUDRATE, timeout=SERIAL_TIMEOUT) as ser:
        try:
            ser.reset_input_buffer()
            send_command(ser, 'h')
            wait_for_text(ser, '>: ')
            for sp in TEST_SETPOINTS:
                send_paired_test_request(ser, sp)
                metadata, description, headers, columns = collect_dataset(ser, EXPECTED_HEADERS, paired=False)
                validate_configuration(metadata, columns, sp)
                name = os.path.join(OUTPUT_DIRECTORY, '{}_{}_sp{}'.format(
                    stamp, metadata['lab_stage'], filename_number_label(sp)))
                chosen = selected_data(columns)
                selected_metadata = dict(metadata)
                selected_metadata['selected_motor'] = RECORD_MOTOR
                selected_metadata['expected_samples'] = len(chosen[0])
                selected_metadata['time_basis'] = 'selected motor sample; origin is paired command release'
                desc = ['# BEGIN TEST'] + ['# {}: {}'.format(k,v) for k,v in selected_metadata.items()] + ['# END HEADER']
                save_csv(name+'_'+RECORD_MOTOR+'.csv', desc, SELECTED_HEADERS, chosen)
                save_plot(name+'_'+RECORD_MOTOR+'.png', metadata, chosen)
                print('Saved ' + name)
                for side in ('left', 'right'):
                    print('{}: dt min/mean/max = {}/{}/{} ms; outside tolerance = {}'.format(
                        side, metadata.get(side+'_control_dt_min_ms'), metadata.get(side+'_control_dt_mean_ms'),
                        metadata.get(side+'_control_dt_max_ms'), metadata.get(side+'_intervals_outside_tolerance')))
            terminate(ser, os.path.join(OUTPUT_DIRECTORY, stamp+'_task_profile.txt'))
        except (KeyboardInterrupt, Exception):
            send_safe_exit(ser)
            raise


if __name__ == '__main__':
    main()

"""ESP32 <-> PC serial protocol (pure python, unit-testable).

ESP32 -> PC :  I,<micros>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>\n   raw int16 counts
PC -> ESP32 :  S,<roll_deg>,<pitch_deg>,<yaw_deg>\n          servo angles
"""


def parse_imu_line(line):
    """Return (t_us, [ax, ay, az, gx, gy, gz]) or None if the line is not a valid IMU line."""
    parts = line.strip().split(',')
    if len(parts) != 8 or parts[0] != 'I':
        return None
    try:
        t_us = int(parts[1])
        vals = [int(p) for p in parts[2:]]
    except ValueError:
        return None
    if t_us < 0 or any(abs(v) > 32768 for v in vals):
        return None
    return t_us, vals


def format_servo_cmd(roll_deg, pitch_deg, yaw_deg):
    return 'S,%.2f,%.2f,%.2f\n' % (roll_deg, pitch_deg, yaw_deg)

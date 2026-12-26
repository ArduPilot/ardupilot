#!/usr/bin/env python3
"""
Check what a desktop-io ArduPilot sees on its peripherals, over MAVLink.

    Tools/scripts/desktop-io/check.py [--url udpin:127.0.0.1:14550] [--time 30]

Listens to the vehicle (started with run.sh), requests the sensor streams
and reports per sensor: present/enabled/healthy from SYS_STATUS, message
rate and plausibility of the values (|a| ~ 1 g at rest, gyro near 0,
pressure and temperature sane, |B| 25..70 uT), the GPS fix, the ADC
inputs (via BATTERY_STATUS / POWER_STATUS) and every STATUSTEXT.
Exit code 0 only if IMU, baro and compass are healthy and plausible.

AP_FLAKE8_CLEAN
"""
import argparse
import math
import sys
import time

from pymavlink import mavutil

SENSORS = [
    ("gyro", mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO),
    ("accel", mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL),
    ("mag", mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG),
    ("baro", mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE),
    ("gps", mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS),
    ("ahrs", mavutil.mavlink.MAV_SYS_STATUS_AHRS),
]


def stats(vals):
    if not vals:
        return (float("nan"),) * 3
    m = sum(vals) / len(vals)
    return m, min(vals), max(vals)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udpin:127.0.0.1:14550")
    ap.add_argument("--time", type=float, default=30)
    args = ap.parse_args()

    m = mavutil.mavlink_connection(args.url, source_system=255)
    hb = m.wait_heartbeat(timeout=30)
    if hb is None:
        print("FAIL: no heartbeat")
        return 2
    print(f"heartbeat from sys {m.target_system}, type {hb.type}, autopilot {hb.autopilot}")
    for sid in (mavutil.mavlink.MAV_DATA_STREAM_ALL,):
        m.mav.request_data_stream_send(m.target_system, m.target_component, sid, 10, 1)

    t0 = time.time()
    counts = {}
    acc, gyr, mag, press, temp = [], [], [], [], []
    texts = []
    sys_status = None
    gps = None
    att = None
    power = None
    batt = None
    while time.time() - t0 < args.time:
        msg = m.recv_match(blocking=True, timeout=1)
        if msg is None:
            continue
        t = msg.get_type()
        counts[t] = counts.get(t, 0) + 1
        if t == "STATUSTEXT":
            texts.append(msg.text)
            print("  STATUSTEXT:", msg.text)
        elif t in ("RAW_IMU", "SCALED_IMU"):
            # ArduPilot: accel in mG, gyro in mrad/s, mag in mGauss
            acc.append(math.sqrt(msg.xacc**2 + msg.yacc**2 + msg.zacc**2) / 1000.0)
            gyr.append(max(abs(msg.xgyro), abs(msg.ygyro), abs(msg.zgyro)) * 0.001 * 180 / math.pi)
            mag.append(math.sqrt(msg.xmag**2 + msg.ymag**2 + msg.zmag**2) * 0.1)  # mGauss -> uT
        elif t == "SCALED_PRESSURE":
            press.append(msg.press_abs)
            temp.append(msg.temperature / 100.0)
        elif t == "ATTITUDE":
            att = msg
        elif t == "SYS_STATUS":
            sys_status = msg
        elif t == "GPS_RAW_INT":
            gps = msg
        elif t == "POWER_STATUS":
            power = msg
        elif t == "BATTERY_STATUS":
            batt = msg
    dt = time.time() - t0

    ok = True
    print(f"\n== {dt:.0f} s, messages: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items()) if k in (
        "HEARTBEAT", "RAW_IMU", "SCALED_PRESSURE", "GPS_RAW_INT", "ATTITUDE", "SYS_STATUS")))

    print("\n== SYS_STATUS (present / enabled / healthy)")
    if sys_status is None:
        print("  no SYS_STATUS")
        ok = False
    else:
        for name, bit in SENSORS:
            p = bool(sys_status.onboard_control_sensors_present & bit)
            e = bool(sys_status.onboard_control_sensors_enabled & bit)
            h = bool(sys_status.onboard_control_sensors_health & bit)
            print(f"  {name:6s} {int(p)} {int(e)} {int(h)}")
            if name in ("gyro", "accel", "mag", "baro") and not (p and h):
                ok = False

    print("\n== values (mean, min, max)")
    a = stats(acc)
    g = stats(gyr)
    b = stats(mag)
    pr = stats(press)
    tc = stats(temp)
    checks = [
        ("|accel| g", a, 0.9 <= a[0] <= 1.1),
        ("max |gyro| deg/s", g, g[0] < 5),
        ("|mag| uT", b, 25 <= b[0] <= 100),
        ("pressure hPa", pr, 900 <= pr[0] <= 1100),
        ("baro temp C", tc, 0 <= tc[0] <= 50),
    ]
    for name, (mean, lo, hi), good in checks:
        print(f"  {name:18s} {mean:9.3f} {lo:9.3f} {hi:9.3f}  {'OK' if good else 'BAD'}")
        ok &= good
    print(f"  RAW_IMU rate {len(acc)/dt:.1f} Hz, SCALED_PRESSURE rate {len(press)/dt:.1f} Hz")

    if att is not None:
        print(f"  attitude roll {math.degrees(att.roll):.1f} pitch {math.degrees(att.pitch):.1f} "
              f"yaw {math.degrees(att.yaw):.1f} deg")

    print("\n== GPS")
    if gps is None:
        print("  no GPS_RAW_INT")
    else:
        print(f"  fix_type {gps.fix_type}, sats {gps.satellites_visible}, "
              f"lat {gps.lat/1e7:.6f} lon {gps.lon/1e7:.6f}, hdop {gps.eph/100:.2f}")

    print("\n== ADC")
    if power is not None:
        print(f"  POWER_STATUS Vcc {power.Vcc/1000:.3f} V")
    if batt is not None:
        print(f"  BATTERY_STATUS voltage {batt.voltages[0]/1000:.3f} V")
    if sys_status is not None and sys_status.voltage_battery != 0xFFFF:
        print(f"  SYS_STATUS battery {sys_status.voltage_battery/1000:.3f} V (BATT_VOLT_PIN x BATT_VOLT_MULT)")
    if power is None and batt is None:
        print("  no POWER_STATUS / BATTERY_STATUS")

    print("\nRESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

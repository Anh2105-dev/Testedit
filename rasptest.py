# ============================================================
# ROV Raspberry Pi server
# Hardware: BNO055 (I2C 0x28), ADS1115 (I2C 0x48, A0),
#           Pixhawk on /dev/serial0 (MAVLink), camera /dev/video0
# NOTE: Motor commands are intentionally inhibited until the
# Pixhawk firmware and its control mapping have been identified.
# ============================================================

from flask import Flask, request, Response, jsonify, render_template, stream_with_context
from flask_cors import CORS
import cv2
import json
import math
import os
import threading
import time

import RPi.GPIO as GPIO
import board
import busio
import adafruit_bno055
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn
from pymavlink import mavutil


# ---------------------------- Flask ----------------------------
app = Flask(__name__)
CORS(app)


# ------------------------- Configuration -----------------------
I2C_BNO055_ADDRESS = 0x28
I2C_ADS1115_ADDRESS = 0x48
ADS_CHANNEL = 0                    # A0: AnalogIn accepts channel index 0..3

PIXHAWK_SERIAL = "/dev/serial0"
# Common starting value only. Change if the UART on Pixhawk is configured
# for another baud rate. Firmware/baud are detected/verified at runtime.
PIXHAWK_BAUD = int(os.getenv("PIXHAWK_BAUD", "57600"))

CAMERA_DEVICE = "/dev/video0"
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720

# IMPORTANT ELECTRICAL ASSUMPTION:
# ADS1115 VDD is assumed to be 3.3 V. Use a 1:1 divider (e.g. 10k + 10k)
# between the 0.5-4.5 V pressure sensor output and ADS A0.
# Divider ratio = V_at_A0 / V_sensor_output. For equal resistors: 0.5.
# NEVER connect 4.5 V directly to ADS A0 when ADS1115 is powered at 3.3 V.
ADS_DIVIDER_RATIO = float(os.getenv("ADS_DIVIDER_RATIO", "0.5"))
PRESSURE_SENSOR_MIN_V = 0.5
PRESSURE_SENSOR_MAX_V = 4.5
PRESSURE_FULL_SCALE_MPA = 1.0
PRESSURE_IS_GAUGE = True       # Assumes 0-1 MPa is gauge pressure.
WATER_DENSITY_KG_M3 = 1000.0   # Fresh-water initial assumption.
GRAVITY_M_S2 = 9.80665

SENSOR_PERIOD = 0.1


# ------------------------- I2C sensors --------------------------
i2c = busio.I2C(board.SCL, board.SDA)
bno055 = None
ads1115 = None
pressure_channel = None
sensor_init_errors = []

try:
    bno055 = adafruit_bno055.BNO055_I2C(i2c, address=I2C_BNO055_ADDRESS)
    print(f"[BNO055] Initialized at I2C 0x{I2C_BNO055_ADDRESS:02X}")
except Exception as exc:
    sensor_init_errors.append(f"BNO055: {exc}")
    print("[BNO055] Initialization error:", exc)

try:
    ads1115 = ADS.ADS1115(i2c, address=I2C_ADS1115_ADDRESS)
    ads1115.gain = 1  # PGA +/-4.096 V; physical input must still stay within GND..VDD.
    pressure_channel = AnalogIn(ads1115, ADS_CHANNEL)
    print(f"[ADS1115] Initialized at I2C 0x{I2C_ADS1115_ADDRESS:02X}, channel A0")
except Exception as exc:
    sensor_init_errors.append(f"ADS1115: {exc}")
    print("[ADS1115] Initialization error:", exc)


# ---------------------- Shared sensor state ---------------------
state_lock = threading.Lock()
sensor_state = {
    # Legacy fields retained for compatibility with the existing web UI.
    "acc": {"x": None, "y": None, "z": None},
    "gyro": {"x": None, "y": None, "z": None},  # deg/s (legacy display)
    "temp": None,
    "pressure": None,             # kPa; retained field for the existing webpage
    "pressure_kpa": None,
    "pressure_mpa": None,
    "adc_voltage": None,
    "pressure_voltage": None,
    "depth": None,
    # Complete BNO055 dataset: 27 values in total.
    "bno055": {
        "euler": {"heading": None, "roll": None, "pitch": None},
        "quaternion": {"w": None, "x": None, "y": None, "z": None},
        "acceleration": {"x": None, "y": None, "z": None},
        "gyroscope": {"x": None, "y": None, "z": None},
        "magnetometer": {"x": None, "y": None, "z": None},
        "linear_acceleration": {"x": None, "y": None, "z": None},
        "gravity": {"x": None, "y": None, "z": None},
        "temperature": None,
        "calibration": {"system": None, "gyroscope": None,
                         "accelerometer": None, "magnetometer": None},
    },
    "bno055_units": {
        "euler": "degree", "quaternion": "unitless",
        "acceleration": "m/s^2", "gyroscope": "rad/s",
        "magnetometer": "uT", "linear_acceleration": "m/s^2",
        "gravity": "m/s^2", "temperature": "degC",
        "calibration": "0..3 (0=uncalibrated, 3=fully calibrated)",
    },
    "bno055_ok": False,
    "pressure_ok": False,
    "sensor_ok": False,
    "sensor_error": "Sensors have not produced a sample yet",
    "timestamp": None,
}

orientation_state = {"pitch": None, "roll": None, "yaw": None}


def clamp(value, low, high):
    return max(low, min(high, value))


def _safe_bno_read(attribute):
    """Read one BNO055 property independently; keep unavailable values as None."""
    try:
        value = getattr(bno055, attribute)
        if value is None:
            return None
        if isinstance(value, (tuple, list)):
            return [None if item is None else float(item) for item in value]
        return float(value)
    except Exception as exc:
        print(f"[BNO055] {attribute} read error: {exc}")
        return None


def _vector_dict(value, keys):
    if not isinstance(value, list) or len(value) != len(keys):
        return {key: None for key in keys}
    return {key: value[index] for index, key in enumerate(keys)}


def read_bno055():
    """Read all 27 BNO055 values without allowing one failed register group to hide the others.

    Adafruit driver units: Euler degrees; gyro rad/s; acceleration and gravity m/s^2;
    magnetometer uT; temperature degC. Calibration order: SYS, GYR, ACC, MAG.
    """
    if bno055 is None:
        raise RuntimeError("BNO055 is not initialized")

    euler = _safe_bno_read("euler")
    quaternion = _safe_bno_read("quaternion")
    acceleration = _safe_bno_read("acceleration")
    gyroscope = _safe_bno_read("gyro")
    magnetometer = _safe_bno_read("magnetic")
    linear_acceleration = _safe_bno_read("linear_acceleration")
    gravity = _safe_bno_read("gravity")
    temperature = _safe_bno_read("temperature")
    calibration_raw = _safe_bno_read("calibration_status")

    # Normalize heading only. Keep roll/pitch as supplied by the sensor.
    if isinstance(euler, list) and len(euler) == 3 and euler[0] is not None:
        euler[0] = euler[0] % 360.0

    calibration = _vector_dict(
        calibration_raw, ("system", "gyroscope", "accelerometer", "magnetometer")
    )
    complete = {
        "euler": _vector_dict(euler, ("heading", "roll", "pitch")),
        "quaternion": _vector_dict(quaternion, ("w", "x", "y", "z")),
        "acceleration": _vector_dict(acceleration, ("x", "y", "z")),
        "gyroscope": _vector_dict(gyroscope, ("x", "y", "z")),
        "magnetometer": _vector_dict(magnetometer, ("x", "y", "z")),
        "linear_acceleration": _vector_dict(linear_acceleration, ("x", "y", "z")),
        "gravity": _vector_dict(gravity, ("x", "y", "z")),
        "temperature": temperature,
        "calibration": calibration,
    }

    # A sample is usable if at least one BNO055 measurement group was read.
    measurement_groups = ("euler", "quaternion", "acceleration", "gyroscope",
                          "magnetometer", "linear_acceleration", "gravity")
    any_measurement = any(
        any(value is not None for value in group.values())
        for name in measurement_groups for group in (complete[name],)
    )
    if not any_measurement and temperature is None and all(v is None for v in calibration.values()):
        raise RuntimeError("No BNO055 data could be read; check I2C connection/power")

    # Legacy fields used by the current page. Preserve gyro display in deg/s.
    acc = complete["acceleration"]
    gyro = complete["gyroscope"]
    e = complete["euler"]
    return {
        "all": complete,
        "pitch": e["pitch"], "roll": e["roll"], "yaw": e["heading"],
        "acc": acc,
        "gyro": {
            axis: (math.degrees(gyro[axis]) if gyro[axis] is not None else None)
            for axis in ("x", "y", "z")
        },
        "temp": temperature,
        "ok": any_measurement,
    }


def read_pressure():
    """Read ADS A0, reconstruct sensor voltage, convert 0.5-4.5 V to 0-1 MPa."""
    if pressure_channel is None:
        raise RuntimeError("ADS1115 A0 is not initialized")
    if not (0.0 < ADS_DIVIDER_RATIO <= 1.0):
        raise ValueError("ADS_DIVIDER_RATIO must be in the range (0, 1]")

    adc_voltage = float(pressure_channel.voltage)
    sensor_voltage = adc_voltage / ADS_DIVIDER_RATIO

    # Clamp out-of-range electrical readings to the sensor's specified range.
    normalized = (clamp(sensor_voltage, PRESSURE_SENSOR_MIN_V, PRESSURE_SENSOR_MAX_V)
                  - PRESSURE_SENSOR_MIN_V) / (PRESSURE_SENSOR_MAX_V - PRESSURE_SENSOR_MIN_V)
    pressure_mpa = normalized * PRESSURE_FULL_SCALE_MPA
    pressure_kpa = pressure_mpa * 1000.0

    if PRESSURE_IS_GAUGE:
        depth_m = (pressure_mpa * 1_000_000.0) / (WATER_DENSITY_KG_M3 * GRAVITY_M_S2)
    else:
        # For an absolute-pressure sensor, subtract atmospheric pressure first.
        # Atmospheric pressure is intentionally not guessed in this version.
        depth_m = 0.0

    return {
        "adc_voltage": adc_voltage,
        "pressure_voltage": sensor_voltage,
        "pressure_mpa": pressure_mpa,
        "pressure_kpa": pressure_kpa,
        "depth": depth_m,
    }


def sensor_worker():
    """Read BNO055 and pressure independently so one device cannot block the other."""
    global sensor_state, orientation_state
    while True:
        errors = []
        bno_data = None
        pressure_data = None

        try:
            bno_data = read_bno055()
        except Exception as exc:
            errors.append(f"BNO055: {exc}")
            print("[SENSOR] BNO055 read error:", exc)

        try:
            pressure_data = read_pressure()
        except Exception as exc:
            errors.append(f"ADS1115: {exc}")
            print("[SENSOR] ADS1115 read error:", exc)

        with state_lock:
            # Start with a shallow copy and replace nested sensor structures explicitly.
            updated = dict(sensor_state)
            updated["timestamp"] = time.time()
            updated["bno055_ok"] = bool(bno_data and bno_data["ok"])
            updated["pressure_ok"] = pressure_data is not None

            if bno_data is not None:
                updated["bno055"] = bno_data["all"]
                updated["acc"] = {
                    k: (round(v, 3) if v is not None else None)
                    for k, v in bno_data["acc"].items()
                }
                updated["gyro"] = {
                    k: (round(v, 3) if v is not None else None)
                    for k, v in bno_data["gyro"].items()
                }
                updated["temp"] = (round(bno_data["temp"], 2)
                                   if bno_data["temp"] is not None else None)
                updated["bno055_error"] = "" if bno_data["ok"] else "No valid measurement group"
                orientation_state = {
                    "pitch": bno_data["pitch"],
                    "roll": bno_data["roll"],
                    "yaw": bno_data["yaw"],
                }
            else:
                updated["bno055_error"] = errors[-1] if errors else "BNO055 unavailable"

            if pressure_data is not None:
                updated.update({
                    "pressure": round(pressure_data["pressure_kpa"], 3),
                    "pressure_kpa": round(pressure_data["pressure_kpa"], 3),
                    "pressure_mpa": round(pressure_data["pressure_mpa"], 6),
                    "adc_voltage": round(pressure_data["adc_voltage"], 4),
                    "pressure_voltage": round(pressure_data["pressure_voltage"], 4),
                    "depth": round(pressure_data["depth"], 3),
                })
            else:
                updated["pressure_error"] = errors[-1] if errors else "ADS1115 unavailable"

            updated["sensor_ok"] = bool(updated["bno055_ok"] and updated["pressure_ok"])
            updated["sensor_error"] = "; ".join(errors)
            sensor_state = updated

        time.sleep(SENSOR_PERIOD)


# ------------------------- Pixhawk MAVLink ----------------------
pixhawk_lock = threading.Lock()
mav_tx_lock = threading.Lock()
mav_connection = None
last_motor_command_time = 0.0
last_pwm_value = 0
MOTOR_CONTROL_ENABLED = os.getenv("ENABLE_PIXHAWK_MOTOR_CONTROL", "0") == "1"
RC_MIN = 1100
RC_NEUTRAL = 1500
RC_MAX = 1900
MOTOR_WATCHDOG_S = 0.45
# Commissioning limit: slider 0..255 is capped to this value.
# Start at 64 (~25% of the available RC range); raise only after bench tests.
MOTOR_PWM_LIMIT = int(os.getenv("MOTOR_PWM_LIMIT", "64"))
if not 1 <= MOTOR_PWM_LIMIT <= 255:
    raise ValueError("MOTOR_PWM_LIMIT must be in the range 1..255")
HEARTBEAT_MAX_AGE_S = 2.5

pixhawk_state = {
    "connected": False,
    "port": PIXHAWK_SERIAL,
    "baud": PIXHAWK_BAUD,
    "autopilot": "Unknown",
    "vehicle_type": "Unknown",
    "firmware_hint": "Not detected",
    "system_id": None,
    "component_id": None,
    "mode": "Unknown",
    "last_heartbeat": None,
    "error": "Waiting for MAVLink heartbeat",
    "motor_control_enabled": MOTOR_CONTROL_ENABLED,
}


def mav_enum_name(enum_name, value):
    try:
        return mavutil.mavlink.enums[enum_name][int(value)].name
    except Exception:
        return str(value)


def describe_firmware(autopilot_value, vehicle_value):
    autopilot_name = mav_enum_name("MAV_AUTOPILOT", autopilot_value)
    vehicle_name = mav_enum_name("MAV_TYPE", vehicle_value)

    if int(autopilot_value) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
        if int(vehicle_value) == getattr(mavutil.mavlink, "MAV_TYPE_SUBMARINE", 12):
            firmware_hint = "ArduPilot family; submarine vehicle (ArduSub likely)"
        else:
            firmware_hint = "ArduPilot family; vehicle subtype needs verification"
    elif int(autopilot_value) == getattr(mavutil.mavlink, "MAV_AUTOPILOT_PX4", 12):
        firmware_hint = "PX4 family"
    else:
        firmware_hint = "Unknown/other MAVLink autopilot"

    return autopilot_name, vehicle_name, firmware_hint


def command_to_rc_channels(commands, pwm_value):
    """
    Convert web directions to ArduSub RC input overrides.
    CH1 pitch, CH2 roll, CH3 heave, CH4 yaw, CH5 surge, CH6 sway.
    Slider 0..255 is thrust magnitude; 0 is neutral.
    """
    strength = clamp(float(pwm_value), 0.0, 255.0) / 255.0
    axes = {"pitch": 0, "roll": 0, "heave": 0, "yaw": 0, "surge": 0, "sway": 0}

    direction_map = {
        "Tien": ("surge", 1), "Lui": ("surge", -1),
        "Trai": ("sway", -1), "Phai": ("sway", 1),
        "Quaytrai": ("yaw", -1), "Quayphai": ("yaw", 1),
        "Lan": ("heave", -1), "Noi": ("heave", 1),
        "Tientrai": ("surge", 1), "Tienphai": ("surge", 1),
        "Luitrai": ("surge", -1), "Luiphai": ("surge", -1),
        "Nghientruoc_Down": ("pitch", 1), "Nghientruoc_Up": ("pitch", -1),
        "Nghiensau_Down": ("pitch", -1), "Nghiensau_Up": ("pitch", 1),
        "Nghientrai_Down": ("roll", -1), "Nghientrai_Up": ("roll", 1),
        "Nghienphai_Down": ("roll", 1), "Nghienphai_Up": ("roll", -1),
    }

    for command in commands:
        item = direction_map.get(str(command).removesuffix("PS2"))
        if item:
            axis, sign = item
            axes[axis] = clamp(axes[axis] + sign, -1.0, 1.0)

    # Diagonal commands also add lateral direction.
    for command in commands:
        c = str(command).removesuffix("PS2")
        if c in ("Tientrai", "Luitrai"):
            axes["sway"] = -1
        elif c in ("Tienphai", "Luiphai"):
            axes["sway"] = 1

    def to_pwm(axis_value):
        return int(round(RC_NEUTRAL + axis_value * strength * (RC_MAX - RC_NEUTRAL)))

    # RC_CHANNELS_OVERRIDE: 1..6 are ArduSub pilot axes; 7..8 ignored.
    return (
        to_pwm(axes["pitch"]), to_pwm(axes["roll"]),
        to_pwm(axes["heave"]), to_pwm(axes["yaw"]),
        to_pwm(axes["surge"]), to_pwm(axes["sway"]),
        65535, 65535
    )


def send_rc_override(commands, pwm_value):
    global last_motor_command_time
    with pixhawk_lock:
        conn = mav_connection
        connected = pixhawk_state["connected"]
        firmware = pixhawk_state["firmware_hint"]
        heartbeat_time = pixhawk_state["last_heartbeat"]

    if not MOTOR_CONTROL_ENABLED:
        return False, "Motor control is locked. Set ENABLE_PIXHAWK_MOTOR_CONTROL=1 only after bench verification."
    if not connected or conn is None:
        return False, "Pixhawk heartbeat is not connected."
    if heartbeat_time is None or (time.time() - heartbeat_time) > HEARTBEAT_MAX_AGE_S:
        return False, "Pixhawk heartbeat is stale; motor command rejected."
    if "ArduPilot" not in firmware or "submarine" not in firmware.lower():
        return False, "Detected firmware/vehicle is not confirmed as ArduSub."

    # Limit initial commissioning thrust even if the web slider is set to 255.
    safe_pwm_value = min(max(float(pwm_value), 0.0), float(MOTOR_PWM_LIMIT))
    channels = command_to_rc_channels(commands, safe_pwm_value)
    with mav_tx_lock:
        conn.mav.rc_channels_override_send(
            conn.target_system or 1,
            conn.target_component or 1,
            *channels
        )
    last_motor_command_time = time.monotonic()
    return True, "RC override sent"


def pixhawk_worker():
    """Maintain MAVLink connection and heartbeat state."""
    global mav_connection
    while True:
        connection = None
        try:
            print(f"[PIXHAWK] Connecting {PIXHAWK_SERIAL} at {PIXHAWK_BAUD} baud...")
            connection = mavutil.mavlink_connection(
                PIXHAWK_SERIAL,
                baud=PIXHAWK_BAUD,
                autoreconnect=True,
                source_system=255,
                dialect="ardupilotmega",
                robust_parsing=True,
            )
            heartbeat = connection.wait_heartbeat(timeout=8)
            if heartbeat is None:
                raise TimeoutError("No MAVLink HEARTBEAT received; check UART, baud rate and TELEM configuration")

            autopilot_name, vehicle_name, firmware_hint = describe_firmware(
                heartbeat.autopilot, heartbeat.type
            )
            with pixhawk_lock:
                mav_connection = connection
                pixhawk_state.update({
                    "connected": True,
                    "autopilot": autopilot_name,
                    "vehicle_type": vehicle_name,
                    "firmware_hint": firmware_hint,
                    "system_id": heartbeat.get_srcSystem(),
                    "component_id": heartbeat.get_srcComponent(),
                    "mode": mavutil.mode_string_v10(heartbeat),
                    "last_heartbeat": time.time(),
                    "error": "",
                })
            print("[PIXHAWK] Heartbeat:", firmware_hint, "| mode:", mavutil.mode_string_v10(heartbeat))

            while True:
                msg = connection.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
                if msg is None:
                    with pixhawk_lock:
                        pixhawk_state["connected"] = False
                        mav_connection = None
                        pixhawk_state["error"] = "Heartbeat timeout"
                    raise TimeoutError("Pixhawk heartbeat timeout")

                autopilot_name, vehicle_name, firmware_hint = describe_firmware(msg.autopilot, msg.type)
                with pixhawk_lock:
                    pixhawk_state.update({
                        "connected": True,
                        "autopilot": autopilot_name,
                        "vehicle_type": vehicle_name,
                        "firmware_hint": firmware_hint,
                        "system_id": msg.get_srcSystem(),
                        "component_id": msg.get_srcComponent(),
                        "mode": mavutil.mode_string_v10(msg),
                        "last_heartbeat": time.time(),
                        "error": "",
                    })
        except Exception as exc:
            with pixhawk_lock:
                pixhawk_state["connected"] = False
                mav_connection = None
                pixhawk_state["error"] = str(exc)
            print("[PIXHAWK] MAVLink error:", exc)
            try:
                if connection is not None:
                    connection.close()
            except Exception:
                pass
            time.sleep(3)


def motor_watchdog_worker():
    """Send neutral RC input if the browser command stream stops."""
    global last_motor_command_time
    while True:
        time.sleep(0.1)
        if not MOTOR_CONTROL_ENABLED:
            continue
        if last_motor_command_time and (time.monotonic() - last_motor_command_time) > MOTOR_WATCHDOG_S:
            try:
                send_rc_override(["Dung"], 0)
            except Exception as exc:
                print("[MOTOR] Watchdog neutral error:", exc)
            last_motor_command_time = 0.0


# -------------------------- GPIO auxiliaries --------------------
# PCA9685 motor PWM and old motor-driver direction GPIO are removed.
# Keep only the independent light and water-pump outputs from the old file.
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
AUX_GPIO_PINS = [21, 18]
for pin in AUX_GPIO_PINS:
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)


# -------------------------- Application state -------------------
mode = "web"
auto_mode = False
pid_active = False
target_values = {"x": 0.0, "pitch": 0.0, "yaw": 0.0, "roll": 0.0, "Dosau": 0.0}
target_x = target_y = target_z = 0.0

# Commands that previously drove the eight thrusters via PCA9685.
MOTOR_COMMANDS = {
    "Tien", "Tientrai", "Tienphai", "Lui", "Luitrai", "Luiphai",
    "Trai", "Phai", "Quaytrai", "Quayphai", "Lan", "Noi",
    "Nghientruoc_Down", "Nghientruoc_Up", "Nghientrai_Down", "Nghientrai_Up",
    "Nghienphai_Down", "Nghienphai_Up", "Nghiensau_Down", "Nghiensau_Up",
    "Dung", "DungPS2",
    "TienPS2", "TientraiPS2", "TienphaiPS2", "LuiPS2", "LuitraiPS2", "LuiphaiPS2",
    "TraiPS2", "PhaiPS2", "QuaytraiPS2", "QuayphaiPS2", "LanPS2", "NoiPS2",
}


@app.route('/get_mode')
def get_mode():
    return jsonify({"mode": mode})


@app.route('/get_auto_mode')
def get_auto_mode():
    return jsonify({"auto_mode": auto_mode})


@app.route('/pixhawk_status')
def get_pixhawk_status():
    with pixhawk_lock:
        result = dict(pixhawk_state)
    if result["last_heartbeat"] is not None:
        result["heartbeat_age_s"] = round(time.time() - result["last_heartbeat"], 2)
    else:
        result["heartbeat_age_s"] = None
    result["motor_pwm_limit"] = MOTOR_PWM_LIMIT
    result["motor_watchdog_s"] = MOTOR_WATCHDOG_S
    result["motor_control_enabled"] = MOTOR_CONTROL_ENABLED
    return jsonify(result)


@app.route('/control', methods=['POST'])
def control():
    global mode, auto_mode, pid_active, target_x, target_y, target_z

    data = request.get_json(silent=True) or {}
    print("[CONTROL] Received:", data)

    if "auto_mode" in data:
        auto_mode = bool(data["auto_mode"])
        return jsonify({"status": "ok", "auto_mode": auto_mode})

    if data.get("mode") == "set":
        requested_mode = data.get("value", "web")
        if requested_mode not in ("web", "ps2"):
            return jsonify({"status": "error", "reason": "Invalid mode"}), 400
        mode = requested_mode
        return jsonify({"status": "ok", "mode": mode})

    if "pid_mode" in data:
        # PID execution is deliberately not enabled until firmware and actuator
        # mapping are verified. Keep the UI request visible without moving motors.
        pid_active = False
        return jsonify({
            "status": "disabled",
            "pid_active": False,
            "reason": "PID-to-Pixhawk output is not configured yet; firmware identification is required",
        })

    cmds = data.get("cmds", [])
    if isinstance(cmds, str):
        cmds = [cmds]
    if cmds is None:
        cmds = []
    if not isinstance(cmds, list):
        return jsonify({"status": "error", "reason": "cmds must be a string or list"}), 400

    if "Set_Target_XYZ" in cmds:
        target_x = float(data.get("accx", 0.0))
        target_y = float(data.get("accy", 0.0))
        target_z = float(data.get("accz", 0.0))
        return jsonify({"status": "ok", "target_xyz": [target_x, target_y, target_z]})

    if "PID_Setpoints" in cmds:
        for key in ("x", "pitch", "yaw", "roll", "Dosau"):
            if key in data:
                target_values[key] = float(data[key])
        return jsonify({"status": "ok", "target_values": target_values})

    if auto_mode and cmds:
        return jsonify({"status": "ignored", "reason": "Auto mode đang bật"})

    if mode == "web" and any(str(c).endswith("PS2") for c in cmds):
        return jsonify({"status": "ignored", "reason": "web mode"})
    if mode == "ps2" and any(not str(c).endswith("PS2") for c in cmds):
        return jsonify({"status": "ignored", "reason": "ps2 mode"})

    # Auxiliary functions remain on Raspberry Pi GPIO.
    for cmd in cmds:
        if cmd in ("Batden", "BatdenPS2"):
            GPIO.output(21, GPIO.HIGH)
        elif cmd in ("Tatden", "TatdenPS2"):
            GPIO.output(21, GPIO.LOW)
        elif cmd in ("Laynuoc", "LaynuocPS2"):
            GPIO.output(18, GPIO.HIGH)
        elif cmd in ("Dunglaynuoc", "DunglaynuocPS2"):
            GPIO.output(18, GPIO.LOW)

    global last_pwm_value
    if "pwmValue" in data:
        try:
            last_pwm_value = int(clamp(float(data["pwmValue"]), 0, 255))
        except (TypeError, ValueError):
            return jsonify({"status": "error", "reason": "pwmValue must be 0..255"}), 400

    motor_cmds = [cmd for cmd in cmds if cmd in MOTOR_COMMANDS]
    if motor_cmds:
        try:
            ok, message = send_rc_override(motor_cmds, last_pwm_value)
        except Exception as exc:
            ok, message = False, f"MAVLink send failed: {exc}"
        with pixhawk_lock:
            detected = pixhawk_state["firmware_hint"]
            connected = pixhawk_state["connected"]
        if not ok:
            return jsonify({
                "status": "disabled",
                "reason": message,
                "pixhawk_connected": connected,
                "firmware_hint": detected,
                "motor_control_enabled": MOTOR_CONTROL_ENABLED,
                "received_commands": motor_cmds,
            }), 409
        return jsonify({
            "status": "ok",
            "message": message,
            "received_commands": motor_cmds,
            "pwmValue": last_pwm_value,
        })

    return jsonify({"status": "ok", "received": cmds, "pwmValue": last_pwm_value})


# ------------------------------ Camera --------------------------
# User confirmed this camera is already working at /dev/video0.
camera = cv2.VideoCapture(CAMERA_DEVICE)
camera.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
camera.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
if not camera.isOpened():
    print(f"[CAMERA] WARNING: cannot open {CAMERA_DEVICE}; other services will continue")
else:
    print(f"[CAMERA] Opened {CAMERA_DEVICE}")


def generate_video():
    while True:
        success, frame = camera.read()
        if not success:
            time.sleep(0.05)
            continue
        ok, buffer = cv2.imencode('.jpg', frame)
        if not ok:
            continue
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
               + buffer.tobytes() + b'\r\n')


@app.route('/video_feed')
def video_feed():
    return Response(generate_video(), mimetype='multipart/x-mixed-replace; boundary=frame')


# --------------------------- SSE streams ------------------------
@app.route('/sensor_stream')
def sensor_stream():
    def generate_sensor_data():
        while True:
            with state_lock:
                data = dict(sensor_state)
            yield f"data: {json.dumps(data)}\n\n"
            time.sleep(0.2)
    return Response(stream_with_context(generate_sensor_data()), mimetype='text/event-stream')


@app.route('/orientation_stream')
def orientation_stream():
    def generate_orientation_data():
        while True:
            with state_lock:
                data = dict(orientation_state)
            yield f"data: {json.dumps(data)}\n\n"
            time.sleep(0.1)
    return Response(stream_with_context(generate_orientation_data()), mimetype='text/event-stream')


@app.route('/charts')
def charts():
    return render_template('charts.html')


# -------------------------- Start workers -----------------------
threading.Thread(target=sensor_worker, daemon=True, name="sensor_worker").start()
threading.Thread(target=pixhawk_worker, daemon=True, name="pixhawk_worker").start()
threading.Thread(target=motor_watchdog_worker, daemon=True, name="motor_watchdog_worker").start()


if __name__ == '__main__':
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True)
    finally:
        try:
            camera.release()
        except Exception:
            pass
        GPIO.cleanup()

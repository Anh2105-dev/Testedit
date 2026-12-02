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
ADS_CHANNEL = ADS.P0                 # A0 on ADS1115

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
    "acc": {"x": 0.0, "y": 0.0, "z": 0.0},
    "gyro": {"x": 0.0, "y": 0.0, "z": 0.0},
    "temp": None,
    "pressure": 0.0,             # kPa; retained field for the existing webpage
    "pressure_kpa": 0.0,
    "pressure_mpa": 0.0,
    "adc_voltage": 0.0,          # voltage measured directly at ADS A0
    "pressure_voltage": 0.0,     # reconstructed sensor output voltage
    "depth": 0.0,                # metres; assumes gauge pressure
    "sensor_ok": False,
    "sensor_error": "Sensors have not produced a sample yet",
}

orientation_state = {"pitch": 0.0, "roll": 0.0, "yaw": 0.0}


def clamp(value, low, high):
    return max(low, min(high, value))


def read_bno055():
    """Return acceleration (m/s^2), gyro (deg/s), Euler angles (deg), temperature."""
    if bno055 is None:
        raise RuntimeError("BNO055 is not initialized")

    # Adafruit BNO055 euler order: heading, roll, pitch (degrees).
    euler = bno055.euler
    acceleration = bno055.acceleration       # m/s^2, includes gravity
    gyro_rad_s = bno055.gyro                 # rad/s
    temperature = bno055.temperature         # sensor temperature, not water temperature

    if euler is None or acceleration is None or gyro_rad_s is None:
        raise RuntimeError("BNO055 returned incomplete data")

    heading, bno_roll, bno_pitch = euler
    ax, ay, az = acceleration
    gx, gy, gz = gyro_rad_s

    values = [heading, bno_roll, bno_pitch, ax, ay, az, gx, gy, gz]
    if any(value is None for value in values):
        raise RuntimeError("BNO055 returned None values")

    return {
        "pitch": float(bno_pitch),
        "roll": float(bno_roll),
        "yaw": float(heading),
        "acc": {"x": float(ax), "y": float(ay), "z": float(az)},
        "gyro": {
            "x": math.degrees(float(gx)),
            "y": math.degrees(float(gy)),
            "z": math.degrees(float(gz)),
        },
        "temp": temperature,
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
    global sensor_state, orientation_state
    while True:
        try:
            bno_data = read_bno055()
            pressure_data = read_pressure()

            new_sensor_state = {
                "acc": {k: round(v, 3) for k, v in bno_data["acc"].items()},
                "gyro": {k: round(v, 3) for k, v in bno_data["gyro"].items()},
                "temp": round(float(bno_data["temp"]), 2) if bno_data["temp"] is not None else None,
                "pressure": round(pressure_data["pressure_kpa"], 3),
                "pressure_kpa": round(pressure_data["pressure_kpa"], 3),
                "pressure_mpa": round(pressure_data["pressure_mpa"], 6),
                "adc_voltage": round(pressure_data["adc_voltage"], 4),
                "pressure_voltage": round(pressure_data["pressure_voltage"], 4),
                "depth": round(pressure_data["depth"], 3),
                "sensor_ok": True,
                "sensor_error": "",
            }
            new_orientation = {
                "pitch": round(bno_data["pitch"], 2),
                "roll": round(bno_data["roll"], 2),
                "yaw": round(bno_data["yaw"], 2),
            }
            with state_lock:
                sensor_state = new_sensor_state
                orientation_state = new_orientation
        except Exception as exc:
            with state_lock:
                sensor_state["sensor_ok"] = False
                sensor_state["sensor_error"] = str(exc)
            print("[SENSOR] Read error:", exc)
        time.sleep(SENSOR_PERIOD)


# ------------------------- Pixhawk MAVLink ----------------------
pixhawk_lock = threading.Lock()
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
    "motor_control_enabled": False,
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


def pixhawk_worker():
    """Listen for heartbeats only. No actuator messages are sent in this phase."""
    while True:
        connection = None
        try:
            print(f"[PIXHAWK] Connecting {PIXHAWK_SERIAL} at {PIXHAWK_BAUD} baud...")
            connection = mavutil.mavlink_connection(
                PIXHAWK_SERIAL,
                baud=PIXHAWK_BAUD,
                autoreconnect=True,
                source_system=255,
            )
            heartbeat = connection.wait_heartbeat(timeout=8)
            if heartbeat is None:
                raise TimeoutError("No MAVLink HEARTBEAT received; check UART, baud rate and TELEM configuration")

            autopilot_name, vehicle_name, firmware_hint = describe_firmware(
                heartbeat.autopilot, heartbeat.type
            )
            with pixhawk_lock:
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
                pixhawk_state["error"] = str(exc)
            print("[PIXHAWK] MAVLink error:", exc)
            try:
                if connection is not None:
                    connection.close()
            except Exception:
                pass
            time.sleep(3)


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

    motor_cmds = [cmd for cmd in cmds if cmd in MOTOR_COMMANDS]
    if motor_cmds:
        with pixhawk_lock:
            detected = pixhawk_state["firmware_hint"]
            connected = pixhawk_state["connected"]
        return jsonify({
            "status": "disabled",
            "reason": "Motor output is locked until Pixhawk firmware and ROV control mapping are verified",
            "pixhawk_connected": connected,
            "firmware_hint": detected,
            "received_commands": motor_cmds,
        }), 409

    return jsonify({"status": "ok", "received": cmds})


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


if __name__ == '__main__':
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True)
    finally:
        try:
            camera.release()
        except Exception:
            pass
        GPIO.cleanup()

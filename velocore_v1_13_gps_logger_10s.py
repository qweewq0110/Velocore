
# ==========================================
# VELOCORE - PROTOTYPE v1.13
# IoT PROJECT | E2026
# Sophie S, 1B5
#
# Integrated TFT, RFID, MPU6050 and GPS firmware
# ==========================================

from machine import Pin, SPI, I2C, ADC
from neopixel import NeoPixel
from mfrc522 import MFRC522
from gps import GPS
import time
import framebuf
import math
import os
import struct


# ==========================================
# 1. CONFIGURATION
# ==========================================

WIDTH = 240
HEIGHT = 320

TFT_SPEED = 10000000
RFID_SPEED = 100000

AUTHORIZED_UIDS = (
    "4A:1E:B9:E3",
)


# Battery development configuration
BATTERY_SIMULATION = True
BATTERY_ADC_PIN = 36
R1 = 3300
R2 = 3300
battery_adc = None


def battery_read(elapsed_ms):
    global battery_adc
    if BATTERY_SIMULATION:
        # Three test values, changing every five seconds.
        voltage = (4.2, 3.75, 3.3)[min(elapsed_ms // 5000, 2)]
    else:
        try:
            if battery_adc is None:
                battery_adc = ADC(Pin(BATTERY_ADC_PIN))
                battery_adc.atten(ADC.ATTN_11DB)
                battery_adc.width(ADC.WIDTH_12BIT)
            voltage = sum(battery_adc.read_uv() for _ in range(20)) / 20000000
            voltage *= (R1 + R2) / R2
        except (OSError, ValueError, AttributeError):
            return None, None
    if not 3.0 <= voltage <= 4.25:
        return voltage, None
    # Linear demonstration only; not calibrated state of charge.
    percent = round(max(0, min(100, (voltage - 3.3) / 0.9 * 100)))
    return voltage, percent


# ==========================================
# 2. HARDWARE INITIALIZATION
# ==========================================

rfid_cs = Pin(5, Pin.OUT, value=1)

cs = Pin(15, Pin.OUT, value=1)
dc = Pin(2, Pin.OUT)
rst = Pin(4, Pin.OUT, value=1)

rfid = MFRC522()

# Shared SPI bus
spi = rfid.spi


def select_tft():

    rfid_cs.value(1)
    cs.value(1)

    spi.init(
        baudrate=TFT_SPEED,
        polarity=0,
        phase=0
    )


def select_rfid():

    cs.value(1)
    rfid_cs.value(1)

    spi.init(
        baudrate=RFID_SPEED,
        polarity=0,
        phase=0
    )


# MPU6050 integration - experimental movement detection
imu = I2C(0, scl=Pin(22), sda=Pin(21), freq=100000)
IMU_ADDRESS = 0x68
last_sample = None
last_report = None
previous_accel = None
last_motion = None
sensor_temp = None
motion_state = "UNKNOWN"
gps = GPS()
print("[GPS] UART initialized")


def init_imu():
    if imu.readfrom_mem(IMU_ADDRESS, 0x75, 1)[0] != 0x68:
        raise ValueError("Unexpected MPU6050 identity")
    imu.writeto_mem(IMU_ADDRESS, 0x6B, b'\x00')
    time.sleep_ms(100)
    imu.writeto_mem(IMU_ADDRESS, 0x1C, b'\x00')
    imu.writeto_mem(IMU_ADDRESS, 0x1B, b'\x00')
    imu.writeto_mem(IMU_ADDRESS, 0x38, b'\x00')
    print("[MPU] Ready at 0x68")


# ESP-NOW brake control (ID6)
# Mount sensor with positive X pointing forward; calibrate at rest.
BRAKE_AXIS = 0
BRAKE_SIGN = 1
BRAKE_ON_G = -0.20
BRAKE_OFF_G = -0.08
REAR_MAC = b"\xA8\x42\xE3\x45\xBC\xFC"
brake_radio = None
brake_zero = 0.0
brake_filtered = 0.0
brake_active = False
brake_last_send = None


def init_brake():
    global brake_radio, brake_zero
    # Keep the frontbox usable if the radio cannot initialize.
    try:
        import network
        import espnow
        wlan = network.WLAN(network.STA_IF)
        wlan.active(True)
        wlan.disconnect()
        wlan.config(channel=1)
        radio = espnow.ESPNow()
        radio.active(True)
        radio.add_peer(REAR_MAC)
        brake_radio = radio
    except (ImportError, OSError, ValueError) as error:
        print("[BRAKE] Radio error:", error)
    total = 0.0
    for _ in range(40):
        raw = imu.readfrom_mem(IMU_ADDRESS, 0x3B, 6)
        total += struct.unpack(">hhh", raw)[BRAKE_AXIS] / 16384
        time.sleep_ms(25)
    brake_zero = total / 40
    print("[BRAKE] Rest offset:", brake_zero)


def send_brake(force=False):
    global brake_last_send
    now = time.ticks_ms()
    if brake_radio is None:
        return
    if not force and brake_last_send is not None and time.ticks_diff(now, brake_last_send) < 200:
        return
    brake_last_send = now
    try:
        brake_radio.send(REAR_MAC, b"BRAKE_ON" if brake_active else b"BRAKE_OFF", False)
    except OSError as error:
        print("[BRAKE] Send error:", error)


def update_brake(a):
    global brake_filtered, brake_active
    value = BRAKE_SIGN * (a[BRAKE_AXIS] - brake_zero)
    brake_filtered = 0.5 * brake_filtered + 0.5 * value
    old = brake_active
    if brake_filtered <= BRAKE_ON_G:
        brake_active = True
    elif brake_filtered >= BRAKE_OFF_G:
        brake_active = False
    if old != brake_active:
        print("[BRAKE]", "ON" if brake_active else "OFF", round(brake_filtered, 2), "g")
    send_brake(old != brake_active)


def stop_brake():
    global brake_active, brake_filtered
    brake_active = False
    brake_filtered = 0.0
    send_brake(True)


def sample_imu():
    global last_sample, last_report, previous_accel
    global last_motion, sensor_temp, motion_state
    now = time.ticks_ms()
    if last_sample is not None and time.ticks_diff(now, last_sample) < 50:
        return
    last_sample = now
    try:
        raw = imu.readfrom_mem(IMU_ADDRESS, 0x3B, 14)
        ax, ay, az, t, gx, gy, gz = struct.unpack(">hhhhhhh", raw)
    except OSError as error:
        stop_brake()
        sensor_temp = None
        motion_state = "UNKNOWN"
        previous_accel = None
        last_motion = None
        if last_report is None or time.ticks_diff(now, last_report) >= 1000:
            print("[MPU] Read error:", error)
            last_report = now
        return
    a = (ax / 16384, ay / 16384, az / 16384)
    rotation = math.sqrt(gx*gx + gy*gy + gz*gz) / 131
    sensor_temp = t / 340 + 36.53
    delta = 0 if previous_accel is None else math.sqrt(sum((a[i]-previous_accel[i])**2 for i in range(3)))
    previous_accel = a
    update_brake(a)
    if last_motion is None or delta > 0.12 or rotation > 12:
        last_motion = now
    motion_state = "MOVING" if time.ticks_diff(now, last_motion) < 1500 else "STILL"
    if last_report is None or time.ticks_diff(now, last_report) >= 1000:
        print("[MPU]", motion_state, "a(g):", tuple(round(v, 2) for v in a), "gyro:", round(rotation, 1), "temp:", round(sensor_temp, 1))
        last_report = now


# Automatic headlight (ID16), cooperative sampling without sleep.
ldr = ADC(Pin(35))
ldr.atten(ADC.ATTN_11DB)
ldr.width(ADC.WIDTH_12BIT)
# NeoPixel ring: eight white pixels and four RFID status pixels.
# Low brightness for current-limited laboratory testing.
ring = NeoPixel(Pin(25), 12)
ring.fill((0, 0, 0))
ring.write()
status_granted = False
WHITE_PIXELS = (0, 1, 2, 3, 8, 9, 10, 11)
STATUS_PIXELS = (4, 5, 6, 7)


def render_ring():
    white = (10, 10, 10) if light_on else (0, 0, 0)
    status = (0, 15, 0) if status_granted else (15, 0, 0)
    for i in WHITE_PIXELS:
        ring[i] = white
    for i in STATUS_PIXELS:
        ring[i] = status
    ring.write()


def set_status_leds(granted):
    global status_granted
    status_granted = granted
    render_ring()


# KS0018: use the verified 1 ms HIGH / 1 ms LOW method.
# Short blocking RFID feedback; no continuous theft alarm yet.
BUZZER_PIN = 33
buzzer = Pin(BUZZER_PIN, Pin.OUT, value=0)


def buzzer_stop():
    buzzer.value(0)


def buzzer_start(duration_ms):
    try:
        for _ in range(duration_ms // 2):
            buzzer.value(1)
            time.sleep_ms(1)
            buzzer.value(0)
            time.sleep_ms(1)
            sample_imu()
    finally:
        buzzer_stop()


LIGHT_ON = 1.50
LIGHT_OFF = 1.90
LIGHT_DELAY_MS = 500
light_on = False
light_pending = None
light_last_sample = None


def update_headlight():
    global light_on, light_pending, light_last_sample
    now = time.ticks_ms()
    if light_last_sample is not None and time.ticks_diff(now, light_last_sample) < 100:
        return
    light_last_sample = now
    voltage = sum(ldr.read_uv() for _ in range(20)) / 20000000
    change = ((not light_on and voltage < LIGHT_ON) or
              (light_on and voltage > LIGHT_OFF))
    if not change:
        light_pending = None
    elif light_pending is None:
        light_pending = now
    elif time.ticks_diff(now, light_pending) >= LIGHT_DELAY_MS:
        light_on = not light_on
        render_ring()
        light_pending = None
        print("[LDR] {:.2f} V | HEADLIGHT: {}".format(voltage, "ON" if light_on else "OFF"))


def monitored_wait(ms):
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < ms:
        update_headlight()
        sample_imu()
        gps.update()
        time.sleep_ms(20)


# ==========================================
# 3. COLOR CONFIGURATION
# ==========================================

def rgb(r, g, b):

    return ((r & 248) << 8) | \
           ((g & 252) << 3) | \
           (b >> 3)


BACKGROUND = rgb(8, 20, 33)
WHITE = rgb(255, 255, 255)
GRAY = rgb(168, 191, 206)
CYAN = rgb(87, 201, 217)
GREEN = rgb(85, 217, 155)
LINE = rgb(48, 69, 85)
RED = rgb(255, 98, 98)

EK_BLUE = 0x01D4
EK_GRAY = 0x4208
BLACK = 0x0000


# ==========================================
# 4. DISPLAY COMMUNICATION
# ==========================================

def command(cmd, data=None):

    rfid_cs.value(1)

    cs.value(0)
    dc.value(0)

    spi.write(bytes([cmd]))

    if data is not None:

        dc.value(1)
        spi.write(data)

    cs.value(1)


def set_window(x0, y0, x1, y1):

    command(0x2A, bytes([
        x0 >> 8, x0 & 255,
        x1 >> 8, x1 & 255
    ]))

    command(0x2B, bytes([
        y0 >> 8, y0 & 255,
        y1 >> 8, y1 & 255
    ]))

    command(0x2C)


def init_display():

    select_tft()

    rst.value(0)
    time.sleep_ms(100)

    rst.value(1)
    time.sleep_ms(150)

    command(0x01)
    time.sleep_ms(150)

    command(0x11)
    time.sleep_ms(150)

    command(0x3A, b'\x55')
    command(0x36, b'\x48')

    command(0x29)
    time.sleep_ms(100)


# ==========================================
# 5. GRAPHICS FUNCTIONS
# ==========================================

def rect(x, y, w, h, color):

    set_window(
        x, y,
        x + w - 1,
        y + h - 1
    )

    pixel = bytes([
        color >> 8,
        color & 255
    ])

    # Send up to eight rows per SPI transaction.
    rows = min(8, h)
    block = pixel * (w * rows)
    cs.value(0)
    dc.value(1)
    try:
        for offset in range(0, h, rows):
            count = min(rows, h - offset)
            spi.write(block if count == rows else block[:count * w * 2])
            update_headlight()
            sample_imu()
    finally:
        cs.value(1)


def text(message, x, y, color, size=1):

    w = len(message) * 8

    buffer = bytearray(w)

    fb = framebuf.FrameBuffer(
        buffer,
        w,
        8,
        framebuf.MONO_HLSB
    )

    fb.text(message, 0, 0, 1)

    # Merge adjacent foreground pixels without overwriting the background.
    for py in range(8):
        px = 0
        while px < w:
            if not fb.pixel(px, py):
                px += 1
                continue
            first = px
            while px < w and fb.pixel(px, py):
                px += 1
            rect(x + first * size, y + py * size,
                 (px - first) * size, size, color)


def centered(message, y, color, size=1):

    w = len(message) * 8 * size

    x = (WIDTH - w) // 2

    text(message, x, y, color, size)


def line(x1, y1, x2, y2, color):

    steps = max(
        abs(x2 - x1),
        abs(y2 - y1)
    )

    for i in range(steps + 1):

        x = x1 + (x2 - x1) * i // max(1, steps)
        y = y1 + (y2 - y1) * i // max(1, steps)

        rect(x, y, 2, 2, color)


def circle(cx, cy, r, color):

    for angle in range(360):

        a = angle * math.pi / 180

        x = int(cx + r * math.cos(a))
        y = int(cy + r * math.sin(a))

        rect(x, y, 2, 2, color)


# ==========================================
# 6. ORIGINAL BICYCLE LOGO
# ==========================================

def bicycle_logo():

    circle(92, 79, 15, CYAN)
    circle(148, 79, 15, CYAN)

    line(92, 79, 108, 51, CYAN)
    line(108, 51, 124, 79, CYAN)
    line(124, 79, 92, 79, CYAN)
    line(124, 79, 140, 49, CYAN)
    line(140, 49, 148, 79, CYAN)
    line(102, 51, 119, 51, CYAN)
    line(134, 44, 146, 44, CYAN)


# ==========================================
# 7. EK STARTUP SCREEN
# ==========================================

def ek_startup():

    select_tft()

    rect(0, 0, WIDTH, HEIGHT, WHITE)

    # Verify original logo file
    if os.stat("ek_logo.rgb565")[6] != 80000:

        raise ValueError("Invalid EK logo size")

    set_window(20, 10, 219, 209)

    cs.value(0)
    dc.value(1)

    try:

        with open("ek_logo.rgb565", "rb") as logo:

            while True:

                data = logo.read(400)

                if not data:
                    break

                spi.write(data)
                update_headlight()
                sample_imu()

    finally:

        cs.value(1)

    centered(
        "IoT PROJECT | E2026",
        220,
        EK_BLUE
    )

    rect(20, 235, 200, 1, EK_BLUE)

    centered(
        "Student-developed prototype",
        245,
        EK_GRAY
    )

    centered("VeloCore", 267, EK_BLUE, 2)

    centered("Sophie S, 1B5", 295, BLACK)

    print("[TFT] EK startup displayed")

    monitored_wait(3000)


# ==========================================
# 8. VELOCORE STARTUP SCREEN
# ==========================================

def velocore_startup():

    select_tft()

    rect(0, 0, WIDTH, HEIGHT, BACKGROUND)

    bicycle_logo()

    centered("VeloCore", 110, WHITE, 3)

    centered("Connected Technology.", 150, GRAY)
    centered("Safer Mobility.", 165, GRAY)

    rect(24, 195, 192, 1, LINE)

    centered("INITIALIZING", 218, CYAN)

    for i in range(24):

        rect(
            24 + i * 8,
            244,
            8,
            4,
            GREEN
        )

        monitored_wait(70)

    rect(0, 210, 240, 24, BACKGROUND)

    centered("SYSTEM ONLINE", 218, GREEN, 2)

    centered("Prototype v1.13", 288, GRAY)

    print("[TFT] VeloCore startup displayed")

    monitored_wait(3000)


# ==========================================
# 9. RFID STANDBY SCREEN
# ==========================================

def rfid_standby():
    set_status_leds(False)

    select_tft()

    rect(0, 0, WIDTH, HEIGHT, BACKGROUND)

    centered("VeloCore", 25, WHITE, 2)

    rect(24, 55, 192, 1, LINE)

    # RFID scan symbol
    line(80, 95, 160, 95, CYAN)
    line(80, 95, 80, 155, CYAN)
    line(160, 95, 160, 155, CYAN)
    line(80, 155, 160, 155, CYAN)

    circle(120, 125, 15, CYAN)

    centered("SCAN RFID", 185, CYAN, 2)

    centered("Present your card", 220, GRAY)

    centered("Prototype v1.13", 288, GRAY)

    print("[RFID] Waiting for card")

    select_rfid()


# ==========================================
# 10. RFID CARD READING
# ==========================================

def read_uid():

    status, tag_type = rfid.request(rfid.REQALL)

    if status != rfid.OK:

        return None

    status, raw_uid = rfid.anticoll()

    if status != rfid.OK:

        return None

    uid = ":".join(
        "{:02X}".format(x)
        for x in raw_uid[:4]
    )

    return uid


# ==========================================
# 11. ACCESS GRANTED
# ==========================================

def access_granted():
    set_status_leds(True)

    select_tft()

    rect(0, 0, WIDTH, HEIGHT, BACKGROUND)

    centered("VeloCore", 25, WHITE, 2)

    circle(120, 115, 35, GREEN)

    line(102, 115, 115, 128, GREEN)
    line(115, 128, 140, 101, GREEN)

    centered("ACCESS", 175, GREEN, 2)
    centered("GRANTED", 200, GREEN, 2)

    centered("Welcome to VeloCore", 245, GRAY)

    buzzer_start(150)
    monitored_wait(2000)


# ==========================================
# 12. ACCESS DENIED
# ==========================================

def access_denied():
    set_status_leds(False)

    select_tft()

    rect(0, 0, WIDTH, HEIGHT, BACKGROUND)

    centered("VeloCore", 25, WHITE, 2)

    circle(120, 115, 35, RED)

    line(103, 98, 137, 132, RED)
    line(137, 98, 103, 132, RED)

    centered("ACCESS", 175, RED, 2)
    centered("DENIED", 200, RED, 2)

    centered("Unauthorized card", 245, GRAY)

    buzzer_start(700)
    monitored_wait(2000)


# ==========================================
# 13. PROTOTYPE DASHBOARD
# ==========================================

# GPS acceptance test: one CSV per unlocked session.
def gps_log_start():
    try:
        index = 1
        while True:
            name = "gps_test_{}.csv".format(index)
            if name not in os.listdir():
                break
            index += 1
        with open(name, "w") as f:
            f.write("elapsed_ms,fix,speed_kmh,course_deg,latitude,longitude,temp_c,battery_percent,battery_simulated\n")
        print("[LOG] Started:", name)
        return name
    except OSError as e:
        print("[LOG] ERROR:", e)
        return None


def gps_log_sample(name, elapsed, data, temp, percent):
    if name is None:
        return
    fix = bool(data["fix"])
    values = (elapsed, int(fix),
              data["speed"] if fix else None,
              data["course"] if fix else None,
              data["latitude"] if fix else None,
              data["longitude"] if fix else None,
              temp, percent, int(BATTERY_SIMULATION))
    try:
        with open(name, "a") as f:
            f.write(",".join("" if v is None else str(v) for v in values) + "\n")
    except OSError as e:
        print("[LOG] ERROR:", e)


def dashboard():
    set_status_leds(True)
    select_tft()
    rect(0, 0, WIDTH, HEIGHT, BACKGROUND)
    centered("VeloCore", 18, CYAN, 2)
    rect(15, 45, 210, 1, LINE)
    centered("SPEED", 65, GRAY)
    centered("km/h", 125, GRAY)
    rect(15, 150, 210, 1, LINE)
    text("DIRECTION", 20, 170, GRAY)
    text("IMU TEMP", 130, 170, GRAY)
    rect(15, 215, 210, 1, LINE)
    text("BAT SIM" if BATTERY_SIMULATION else "BAT EST", 155, 230, GRAY)
    text("-- %", 155, 250, WHITE)
    rect(15, 280, 210, 1, LINE)
    centered("Scan card to lock", 295, CYAN)
    print("[TFT] Dashboard displayed")

    log_name = gps_log_start()
    start = time.ticks_ms()
    last_update = None
    last_log = None
    last_speed = last_course = last_temp = last_position = None
    last_battery = None

    last_rfid_poll = None
    while True:
        update_headlight()
        sample_imu()
        gps.update()
        now = time.ticks_ms()
        if last_rfid_poll is None or time.ticks_diff(now, last_rfid_poll) >= 200:
            last_rfid_poll = now
            select_rfid()
            try:
                uid = read_uid()
            finally:
                select_tft()
            if uid in AUTHORIZED_UIDS:
                print("[ACCESS] MANUAL LOCK")
                print("[LOG] Finished:", log_name)
                return
        if last_update is None or time.ticks_diff(now, last_update) >= 1000:
            data = gps.get_data()
            speed = "--"
            course = "--"
            if data["fix"] and data["speed"] is not None:
                speed = "{:.1f}".format(data["speed"])
                if data["speed"] >= 2.0 and data["course"] is not None:
                    course = "{:.1f} deg".format(data["course"])
            if speed != last_speed:
                rect(0, 85, 240, 32, BACKGROUND)
                centered(speed, 85, WHITE, 4 if len(speed) <= 7 else 2)
                last_speed = speed
            gps.update()
            if course != last_course:
                rect(20, 190, 105, 16, BACKGROUND)
                text(course, 20, 190, WHITE)
                last_course = course
            temp = "--" if sensor_temp is None else "{:.1f} C".format(sensor_temp)
            if temp != last_temp:
                rect(130, 190, 110, 16, BACKGROUND)
                text(temp, 130, 190, WHITE)
                last_temp = temp
            gps.update()
            if data["fix"]:
                position = (True, "{:.5f}".format(data["latitude"]),
                            "{:.5f}".format(data["longitude"]))
            else:
                position = (False, "--", "--")
            if position != last_position:
                rect(15, 225, 135, 50, BACKGROUND)
                if position[0]:
                    text("GPS FIX", 20, 230, GREEN)
                    text("LAT " + position[1], 20, 247, WHITE)
                    text("LON " + position[2], 20, 263, WHITE)
                else:
                    text("GPS NO FIX", 20, 230, RED)
                    text("Waiting...", 20, 250, GRAY)
                last_position = position
            voltage, percent = battery_read(time.ticks_diff(now, start))
            if last_log is None or time.ticks_diff(now, last_log) >= 10000:
                gps_log_sample(log_name, time.ticks_diff(now, start), data, sensor_temp, percent)
                last_log = now
            battery = "-- %" if percent is None else "{} %".format(percent)
            voltage_text = "-- V" if voltage is None else "{:.2f} V".format(voltage)
            if (battery, voltage_text) != last_battery:
                rect(155, 247, 85, 29, BACKGROUND)
                text(battery, 155, 250, WHITE)
                text(voltage_text, 155, 263, GRAY)
                last_battery = (battery, voltage_text)
            print("[BAT SIM]" if BATTERY_SIMULATION else "[BAT EST]", voltage, percent)
            gps.update()
            print("[GPS]", data)
            last_update = now
        time.sleep_ms(50)


# ==========================================
# 14. WAIT FOR CARD REMOVAL
# ==========================================

def wait_for_card_removal():

    select_rfid()
    print("[RFID] Remove card")
    absent_since = None
    while True:
        uid = read_uid()
        now = time.ticks_ms()
        if uid is not None:
            absent_since = None
        elif absent_since is None:
            absent_since = now
        elif time.ticks_diff(now, absent_since) >= 600:
            break
        monitored_wait(50)
    print("[RFID] Ready for next card")


# ==========================================
# 15. MAIN PROGRAM
# ==========================================

def main():

    print("============================")
    print("VELOCORE - PROTOTYPE v1.13")
    print("============================")

    select_rfid()

    print("[RFID] Version:", hex(rfid.version()))

    init_imu()
    init_brake()
    init_display()
    render_ring()

    ek_startup()

    velocore_startup()

    rfid_standby()

    while True:

        update_headlight()
        sample_imu()
        uid = read_uid()

        if uid is not None:

            print("[RFID] UID:", uid)

            if uid in AUTHORIZED_UIDS:

                print("[ACCESS] GRANTED")

                access_granted()

                wait_for_card_removal()
                dashboard()

            else:

                print("[ACCESS] DENIED")

                access_denied()

            rfid_standby()

            wait_for_card_removal()

        monitored_wait(200)


try:
    main()
finally:
    stop_brake()
    buzzer_stop()
    ring.fill((0, 0, 0))
    ring.write()

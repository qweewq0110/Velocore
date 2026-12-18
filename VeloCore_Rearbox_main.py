import network
import espnow
from machine import Pin
from time import ticks_ms, ticks_diff

brake_light = Pin(33, Pin.OUT)
brake_light.value(0)

wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.disconnect()
wlan.config(channel=1)

esp = espnow.ESPNow()
esp.active(True)

last_message = ticks_ms()

print("VeloCore v1.9 - Rearbox")
print("Waiting for frontbox...")

try:
    while True:
        host, msg = esp.recv(100)
        if msg == b"BRAKE_ON":
            brake_light.value(1)
            last_message = ticks_ms()
            print("BRAKE ON")
        elif msg == b"BRAKE_OFF":
            brake_light.value(0)
            last_message = ticks_ms()
            print("BRAKE OFF")
        if ticks_diff(ticks_ms(), last_message) > 2000:
            brake_light.value(0)
finally:
    brake_light.value(0)

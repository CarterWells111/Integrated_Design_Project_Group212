from machine import ADC, Pin
from time import sleep

sensor = ADC(Pin(26))  # GP26 / ADC0
ADC_REFERENCE_V = 3.2

while True:
    readings = [sensor.read_u16() for _ in range(20)]
    average = sum(readings) / len(readings)
    voltage = average * ADC_REFERENCE_V / 65535

    print("Hall output: {:.3f} V".format(voltage))
    sleep(0.2)
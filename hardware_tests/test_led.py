from machine import Pin
from utime import sleep

'''
def test_led(led_pin):
    #led_pin = 28  # Pin 28 = GP28 (labelled 34 on the jumper)
    led = Pin(led_pin, Pin.OUT)

    while True:
        # Flash the LED
        print("Flashing LED")
        led.value(1)
        sleep(0.5)
        led.value(0)
        sleep(0.5)

if __name__ == "__main__":
    test_led(28)
    test_led(17)
    test_led(27)
'''
while True:
    for number in (28, 17, 27):
        led = Pin(number, Pin.OUT)
        print("Testing GP", number)
        for _ in range(6):
            led.value(1)
            sleep(0.5)
            led.value(0)
            sleep(0.5)
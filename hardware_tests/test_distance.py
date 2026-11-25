from machine import Pin, I2C
from utime import sleep_ms, ticks_ms, ticks_diff
from VL53L0X import VL53L0X

# Distance sensor test for the DFRobot Gravity VL53L0X ToF sensor (30-2000 mm, I2C address 0x29;
# PicoBot - Getting Started p.26). Copy this file to the board root and libs/VL53L0X/ to /libs/VL53L0X/.
# Wiring (M212 interface board, 17 Nov layout, no resistor on the I2C lines):
#   J_D1 (Distance 1): header pin 11 (GP8, SDA) and pin 12 (GP9, SCL), I2C0
#   J_D2 (Distance 2): header pin 14 (GP10, SDA) and pin 15 (GP11, SCL), I2C1
#   V = 3V3 rail, G = GND bus. Check the connector marking against the sensor plug before plugging in,
#   and measure the V pin with a meter first (3V3 only).
# Both sensors answer at 0x29, which is fine because they sit on separate I2C buses.
SENSORS = {
    "D1": dict(id=0, sda=8, scl=9),
    "D2": dict(id=1, sda=10, scl=11),
}
DEFAULT = "D1"

# Bench: with nothing in front the library returns 8190 (not an error). The sensor range is 30-2000 mm,
# so anything above this limit is treated as "no target".
OUT_OF_RANGE_MM = 2000

# Bench 24 Nov, D1 on the bench, ruler zero on the sensor front, block face as target, ~16 readings each:
#   ruler 50 mm -> mean 76.6 (73-79);  100 mm -> 129.1 (126-132);  200 mm -> 219.0 (213-223).
# The offset shrinks with distance (+27, +29, +19 mm), so it is not a pure fixed offset.
# Least-squares fit through the three means: reading = 0.94 * true + 32 mm, residuals within 3 mm.
# Only valid for 50-200 mm and for this bench setup; redo it with the sensor mounted on the vehicle.
CAL_OFFSET_MM = 32
CAL_SCALE = 0.94


def corrected(mm):
    "Reading converted to the ruler distance with the bench fit above"
    return (mm - CAL_OFFSET_MM) / CAL_SCALE


def bus(name):
    "I2C bus for sensor 'D1' or 'D2'"
    s = SENSORS[name]
    return I2C(id=s["id"], sda=Pin(s["sda"]), scl=Pin(s["scl"]))


def make_sensor(name=DEFAULT):
    "Start one VL53L0X in continuous ranging mode"
    sensor = VL53L0X(bus(name))
    sensor.start()
    return sensor


def test_distance_scan():
    "Wiring check: list the I2C addresses on both buses. A fitted VL53L0X shows up as 41 (0x29)"
    for name in SENSORS:
        try:
            found = bus(name).scan()
        except OSError as e:
            found = f"bus error {e}"
        print(name, "->", [hex(a) for a in found] if isinstance(found, list) else found)


def test_distance_raw(name=DEFAULT):
    "Print distance in mm, about 5 times a second. Hold a block at known distances and compare with a ruler"
    sensor = make_sensor(name)
    try:
        while True:
            d = sensor.read()
            print(f"{name}: {d} mm (~{corrected(d):.0f} mm corrected)" if d <= OUT_OF_RANGE_MM else f"{name}: no target ({d})")
            sleep_ms(200)
    finally:
        sensor.stop()


def test_distance_stats(name=DEFAULT, n=50):
    "Fix a target at a known distance (ruler), then compare the mean with the ruler and look at the spread"
    sensor = make_sensor(name)
    try:
        print(f"Reading {n} samples, keep the target still ...")
        vals = [sensor.read() for _ in range(n)]
    finally:
        sensor.stop()
    mean = sum(vals) / n
    sd = (sum((v - mean) ** 2 for v in vals) / n) ** 0.5
    print(f"{name}: mean={mean:.1f} mm  min={min(vals)}  max={max(vals)}  sd={sd:.1f}")
    print("offset = ruler distance - mean; record it with the target colour and surface")


def test_distance_rate(name=DEFAULT, n=50):
    "How often a new reading comes out: shows how fast the vehicle can react to it"
    sensor = make_sensor(name)
    try:
        t0 = ticks_ms()
        for _ in range(n):
            sensor.read()
        dt = ticks_diff(ticks_ms(), t0)
    finally:
        sensor.stop()
    print(f"{name}: {n} readings in {dt} ms = {dt / n:.0f} ms each")


def test_distance_near(name=DEFAULT, near_mm=100):
    "Steady yes/no: is something closer than near_mm. Prints only when the answer changes"
    sensor = make_sensor(name)
    state = None
    print(f"Move a block in and out of {near_mm} mm; Ctrl+C or Stop to exit")
    try:
        while True:
            d = sensor.read()
            near = d <= near_mm
            if near != state:
                state = near
                print(f"NEAR ({d} mm)" if near else f"clear ({d} mm)")
    finally:
        sensor.stop()


if __name__ == "__main__":
    # test_distance_scan()
    # test_distance_raw()
    test_distance_stats()
    # test_distance_rate()
    # test_distance_near()

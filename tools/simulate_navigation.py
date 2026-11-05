"""Demonstrate event-driven navigation across synthetic segment lengths."""

from drivers.simulated import SimulatedMotion
from interfaces import ARRIVED, RUNNING
from navigation import EventNavigation
from tools.simulate import ManualClock


def frame(branches=None, marker=None):
    return {"line_visible": True, "branches": branches,
            "marker": marker, "blocked": False}


def demonstration(straight_frames):
    frames = ([frame()] * straight_frames
              + [frame(branches=("LEFT", "STRAIGHT"))] * 2
              + [frame()] * (straight_frames + 2)
              + [frame(marker="demo_pickup_aligned")] * 2)
    clock = ManualClock()
    motion = SimulatedMotion(frames)
    routes = {("demo_home", "demo_pickup"):
              (("JUNCTION", "LEFT"), ("MARKER", "demo_pickup_aligned"))}
    nav = EventNavigation(routes, motion, clock, "demo_home")
    nav.start("demo_pickup")
    for _ in range(500):
        status = nav.update()
        if status != RUNNING:
            break
        clock.advance(20)
    else:
        nav.stop()
        raise RuntimeError("demo exceeded its tick budget")
    print("straight_frames=%d status=%s turns=%s" %
          (straight_frames, status, ",".join(motion.turns)))
    if status != ARRIVED or motion.turns != ["LEFT"]:
        raise RuntimeError("unexpected synthetic navigation outcome")


def main():
    print("SIMULATION ONLY: supplied observations; no real sensors, geometry or steering.")
    demonstration(2)
    demonstration(20)


if __name__ == "__main__":
    main()

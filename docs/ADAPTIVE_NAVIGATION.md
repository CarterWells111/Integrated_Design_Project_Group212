# Event-driven navigation

The robot follows the line, selects branches at observed junctions, and stops when sensors confirm alignment at the destination. Route configuration requires symbolic poses and events. Segment lengths, table dimensions and vehicle dimensions are unnecessary for route execution. The same route can run on tables with the same topology and different segment lengths or surfaces. An unfamiliar topology would require additional node identification and exploration.

`Mission` selects the next target, including polarity-specific depots. `EventNavigation` executes the route and reports arrival or failure. `LineMotion` interprets calibrated inputs and controls the wheels. See the [interface contract](INTERFACES.md) and [motion guide](MOTION.md).

## Configure routes and headings

Each route maps a directed pair of poses to a sequence of events. A pose includes the agreed heading. If a station can be approached from opposite directions, use separate pose IDs or verify that the robot reaches the same heading before declaring arrival. Left and right are relative to the robot's current heading.

This synthetic route follows the line to a confirmed left turn, then stops at the pickup alignment marker.

```python
routes = {
    ("home_east", "pickup_a_north"): (
        ("JUNCTION", "LEFT"),
        ("MARKER", "pickup_a_aligned"),
    ),
}
```

Use `CHECKED_JUNCTION` with `(direction, branches)` to require the full observed branch set. Use `MANEUVER` with `UTURN` for an explicit turn from a known pose. Every route ends at an observable alignment marker.

`OPTIONAL_JUNCTION` is permitted only at step zero for a straight departure. It must precede a `CHECKED_JUNCTION` with a distinct branch set. The first confirmed junction either executes the optional crossing or matches and immediately executes the next checked junction. This handles the start-box T when the verified starting pose can lie before, on or past it. Other junctions fault. The route compiler also validates the combined route so this step cannot appear after an intermediate checkpoint.

`routes.build_mission_routes(plan, legs)` checks coverage before driving, including skipped pickups, both polarity destinations and returns. It prefers a direct leg, otherwise combines the fewest directed legs. Each intermediate marker is a checkpoint and must establish the pose and heading required by the next leg. Configure real routes from observed junctions and station signals. The [16 November line test](../line_test_1116/README.md) is a separate route with checked junctions.

## Establish observable feedback

| Observation | What the adapter establishes |
| --- | --- |
| `line_visible` | A reliable track observation. |
| `branches` | The usable `LEFT`, `STRAIGHT` and `RIGHT` directions at a junction, or `None` away from a junction. Report only observed directions. |
| `marker` | A station alignment candidate identified by observable features such as track geometry or a fixed station signal. Pickup alignment must work even when the bay is empty. |
| `stationary` | Fresh evidence of standstill after the zero command. If a legacy adapter omits it, its marker already establishes a stopped pose. |
| `blocked` | An obstacle detected by the available sensors. |
| `parking_approach` | An aligned home approach before full entry, used with a verified straight continuation through the box junction. The home marker requires evidence that the whole robot is in the box. |

`follow_line()` applies one bounded steering update. `begin_turn(direction)` starts a junction crossing, turn or U-turn. `update_turn()` uses departure, correct line reacquisition and standstill feedback to report completion. `stop()` commands zero drive and can be repeated. Check that the fitted sensors can distinguish the required track, branches, turn exits and station signals.

## Confirm events and stop safely

- Junctions require consecutive matching observations. Stable valid track away from a junction rearms detection. This prevents the junction at startup or at a checkpoint from being counted again. Uncertain or lost line samples cannot rearm it.
- A marker requires reliable absence or departure evidence followed by repeated matching observations. Departure evidence can carry through a turn. At a candidate marker, command zero and confirm standstill and alignment before reporting arrival.
- A brief line dropout during line following stops the wheels until reliable observations return. Persistent line loss, an unexpected junction, a missing branch, invalid feedback or a deadline faults the route and commands zero drive. Deadlines bound the wait for evidence.
- An interrupted route invalidates the current pose. After stop or fault, inspect the robot, re-establish a known location and heading, and create a new navigation and mission instance.

Tune confirmation counts and deadlines against the actual sampling rate, speed and turn response. Use the [hardware bring-up checklist](PHASE1.md) to verify the physical feedback, parking and stop response on the chassis.

## Desktop verification

```powershell
python -m unittest discover -s tests -v
python -m tools.simulate
python -m tools.simulate_navigation
python -m tools.simulate_motion
```

The navigation demo runs the same event route over different synthetic segment lengths. The motion demo combines synthetic steering and cargo feedback to complete two deliveries and return. Physical sensor readings, wheel response, alignment and parking remain to be verified on the robot.

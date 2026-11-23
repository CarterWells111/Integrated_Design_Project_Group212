"""Symbolic field topology transcribed from the team's 23 November diagram.

No distances, GPIOs or motor commands live here. This is a team route plan,
not a replacement for the course's magnetic-polarity delivery rules.
"""

MISSION_ORDER = (
    ("A", "L", "Loading 1"),
    ("A", "U", "Loading 2"),
    ("B", "L", "Loading 3"),
    ("B", "U", "Loading 4"),
)


def rack_slots(rack, level):
    if rack not in ("A", "B") or level not in ("L", "U"):
        raise ValueError("Use rack A/B and level L/U")
    return tuple("%s%d%s" % (rack, number, level) for number in range(1, 7))


# Junctions are listed from the start end towards the rack end.
AISLES = {
    "LEFT_LOWER": ("Loading 2", "Loading 1") + rack_slots("A", "L"),
    "RIGHT_LOWER": ("Loading 3", "Loading 4") + rack_slots("B", "L"),
    "CENTRE_UPPER_LEFT": rack_slots("A", "U"),
    "CENTRE_UPPER_RIGHT": rack_slots("B", "U"),
}

# An edge is (end A, end B, surface). Edges describe physical connectivity in
# both directions; a route must still choose its arrival heading and turn.
NODES = {
    "HOME": ("start_finish_junction", "L"),
    "BOX_RAMP_EDGE": ("start_box_boundary", "L"),
    "LEFT_CORNER": ("corner", "L"),
    "RIGHT_CORNER": ("corner", "L"),
    "LEFT_CAP": ("line_end", "L"),
    "RIGHT_CAP": ("line_end", "L"),
    "RAMP_FOOT": ("ramp", "L"),
    "RAMP_TOP": ("ramp", "U"),
    "CENTRE_CAP": ("line_end", "U"),
}
_edges = [("LEFT_CORNER", "HOME", "lower"),
          ("HOME", "RIGHT_CORNER", "lower"),
          ("HOME", "BOX_RAMP_EDGE", "inside_start_box"),
          ("BOX_RAMP_EDGE", "RAMP_FOOT", "ramp_approach"),
          ("RAMP_FOOT", "RAMP_TOP", "ramp")]
for _aisle, _corner, _cap in (("LEFT_LOWER", "LEFT_CORNER", "LEFT_CAP"),
                             ("RIGHT_LOWER", "RIGHT_CORNER", "RIGHT_CAP")):
    _previous = _corner
    for _station in AISLES[_aisle]:
        _junction = "J_" + _station
        NODES[_junction] = ("junction", "L")
        NODES[_station] = ("loading_area" if _station.startswith("Loading") else "rack", "L")
        _edges.append((_previous, _junction, "lower"))
        _edges.append((_junction, _station, "lower_spur"))
        _previous = _junction
    _edges.append((_previous, _cap, "lower"))

_previous = "RAMP_TOP"
for _number in range(1, 7):
    _junction = "J_UPPER_%d" % _number
    NODES[_junction] = ("junction", "U")
    _edges.append((_previous, _junction, "upper"))
    for _rack in ("A", "B"):
        _station = "%s%dU" % (_rack, _number)
        NODES[_station] = ("rack", "U")
        _edges.append((_junction, _station, "upper_spur"))
    _previous = _junction
_edges.append((_previous, "CENTRE_CAP", "upper"))
EDGES = tuple(_edges)
del _edges, _previous, _junction, _station, _rack, _number, _aisle, _corner, _cap


def neighbours(node):
    if node not in NODES:
        raise ValueError("Unknown field node")
    return tuple(b if a == node else a for a, b, surface in EDGES
                 if a == node or b == node)


def first_branch(aisle, station):
    """One-based branch count when travelling away from the start end."""
    return AISLES[aisle].index(station) + 1


def return_branches(aisle, station, destination):
    """Branches after leaving station, travelling towards the start end."""
    count = AISLES[aisle].index(station) - AISLES[aisle].index(destination)
    if count <= 0:
        raise ValueError("Destination must be nearer the start end")
    return count

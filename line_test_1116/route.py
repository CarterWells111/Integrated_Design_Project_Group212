"""Directed poses and junction signatures for the yellow example route.

Names describe the diagram, not sensor codes. The board feedback provider
must establish station identity, alignment and parking on the real table.
"""

START = "start_box_east"
RACK = "B3L_west"
LOADING = "loading_4_west"
FINISH = "start_box_west"
HOME_MARKER = "start_box_parked"
RACK_MARKER = "B3L_aligned"
LOADING_MARKER = "loading_4_aligned"


def count_side_branches(side, count, *, turn_at_last=True):
    """Cross distinct branches on one side, optionally turning into the last."""
    if side not in ("LEFT", "RIGHT") or type(count) is not int or count <= 0:
        raise ValueError("provide a branch side and a positive count")
    branches = (side, "STRAIGHT")
    crossing = ("CHECKED_JUNCTION", ("STRAIGHT", branches))
    if not turn_at_last:
        return (crossing,) * count
    return (crossing,) * (count - 1) + (("CHECKED_JUNCTION", (side, branches)),)


ROUTES = {
    (START, RACK): (
        ("OPTIONAL_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # Start-box T.
        ("CHECKED_JUNCTION", ("LEFT", ("LEFT",))),  # Southeast elbow, then north.
        # Loading 3, Loading 4, B1L, B2L, B3L.
        *count_side_branches("LEFT", 5),
        ("MARKER", RACK_MARKER),
    ),
    (RACK, LOADING): (
        ("MANEUVER", "UTURN"),  # Leave the rack spur facing east.
        ("CHECKED_JUNCTION", ("RIGHT", ("LEFT", "RIGHT"))),  # Join southbound.
        # B2L, B1L, Loading 4.
        *count_side_branches("RIGHT", 3),
        ("MARKER", LOADING_MARKER),
    ),
    (LOADING, FINISH): (
        ("MANEUVER", "UTURN"),  # Leave the loading spur facing east.
        ("CHECKED_JUNCTION", ("RIGHT", ("LEFT", "RIGHT"))),  # Join southbound.
        *count_side_branches("RIGHT", 1, turn_at_last=False),  # Loading 3.
        ("CHECKED_JUNCTION", ("RIGHT", ("RIGHT",))),  # Southeast elbow, then west.
        ("MARKER", HOME_MARKER),
    ),
}

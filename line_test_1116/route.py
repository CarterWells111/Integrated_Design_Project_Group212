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


ROUTES = {
    (START, RACK): (
        ("OPTIONAL_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # Start-box T.
        ("CHECKED_JUNCTION", ("LEFT", ("LEFT",))),  # Southeast elbow, then north.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # Loading 3.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # Loading 4.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # B1L.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("LEFT", "STRAIGHT"))),  # B2L.
        ("CHECKED_JUNCTION", ("LEFT", ("LEFT", "STRAIGHT"))),  # Into B3L.
        ("MARKER", RACK_MARKER),
    ),
    (RACK, LOADING): (
        ("MANEUVER", "UTURN"),  # Leave the rack spur facing east.
        ("CHECKED_JUNCTION", ("RIGHT", ("LEFT", "RIGHT"))),  # Join southbound.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("RIGHT", "STRAIGHT"))),  # B2L.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("RIGHT", "STRAIGHT"))),  # B1L.
        ("CHECKED_JUNCTION", ("RIGHT", ("RIGHT", "STRAIGHT"))),  # Into Loading 4.
        ("MARKER", LOADING_MARKER),
    ),
    (LOADING, FINISH): (
        ("MANEUVER", "UTURN"),  # Leave the loading spur facing east.
        ("CHECKED_JUNCTION", ("RIGHT", ("LEFT", "RIGHT"))),  # Join southbound.
        ("CHECKED_JUNCTION", ("STRAIGHT", ("RIGHT", "STRAIGHT"))),  # Loading 3.
        ("CHECKED_JUNCTION", ("RIGHT", ("RIGHT",))),  # Southeast elbow, then west.
        ("MARKER", HOME_MARKER),
    ),
}

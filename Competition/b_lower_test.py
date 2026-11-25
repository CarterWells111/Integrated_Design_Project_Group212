"""Run B1L..B6L -> Loading 3 -> home. Console start only."""

try:
    from . import route_common as common
except ImportError:
    import route_common as common

TEST_PICKUP_BAY = 6
PICKUP_TURN_CONTACTS = 3
B5_LINK_REVERSE_MS = 2800
UNLOAD_SIDE = "RIGHT"
UNLOAD_BRANCH_ADJUSTMENT = -1  # The first return branch is passed during aisle re-entry.
BAY_ENTRY_TRIM_DUTY = 0.35
BAY_ENTRY_TRIM_TIMEOUT_MS = None  # Keep trimming until target feedback or operator stop.
LEG_TIMEOUT_MS = 60000
RAMP_FOLLOW_DUTY = 0.60  # Unused by this lower-level route.
PROFILE = {"name": "B lower", "rack": "B", "level": "L", "destination": "Loading 3"}


class CompetitionController(common.RouteController):
    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        profile = dict(PROFILE)
        profile.update(leg_timeout_ms=LEG_TIMEOUT_MS, ramp_duty=RAMP_FOLLOW_DUTY,
                       pickup_turn_contacts=PICKUP_TURN_CONTACTS,
                       bay_link_reverse_overrides={5: B5_LINK_REVERSE_MS},
                       unload_side=UNLOAD_SIDE,
                       unload_branch_adjustment=UNLOAD_BRANCH_ADJUSTMENT,
                       bay_entry_trim_duty=BAY_ENTRY_TRIM_DUTY,
                       bay_entry_trim_timeout_ms=BAY_ENTRY_TRIM_TIMEOUT_MS)
        common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                        test_pickup_bay, detector)


def run_route(pins, drive, clock, gripper, output=print, **options):
    return common.run_route(CompetitionController, pins, drive, clock, gripper, output, **options)


def board_main():
    common.board_main(CompetitionController, "B lower -> Loading 3 -> home")


if __name__ == "__main__":
    board_main()

"""Run B1L..B6L -> Loading 3 -> home. Console start only."""

try:
    from . import route_common as common
except ImportError:
    import route_common as common

TEST_PICKUP_BAY = 6
PICKUP_TURN_CONTACTS = 3
UNLOAD_SIDE = "RIGHT"
LEG_TIMEOUT_MS = 60000
RAMP_FOLLOW_DUTY = 0.60  # Unused by this lower-level route.
PROFILE = {"name": "B lower", "rack": "B", "level": "L", "destination": "Loading 3",
           "hall_threshold_v": 0.060}


class CompetitionController(common.RouteController):
    loading_gap_ms = 2000
    loading_branches_after_gap = {"Loading 4": 1, "Loading 3": 2}
    _pickup_turn_target = PICKUP_TURN_CONTACTS
    spur_min_ms_by_bay = {2: 600}  # The B2L line ended after about 0.8 s on the track.

    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        profile = dict(PROFILE)
        profile.update(leg_timeout_ms=LEG_TIMEOUT_MS, ramp_duty=RAMP_FOLLOW_DUTY,
                       pickup_turn_contacts=self._pickup_turn_target,
                       unload_side=UNLOAD_SIDE,
                       unload_branch_confirmations=1)
        common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                        test_pickup_bay, detector)


def run_route(pins, drive, clock, gripper, output=print, **options):
    return common.run_route(CompetitionController, pins, drive, clock, gripper, output, **options)


def board_main():
    common.board_main(CompetitionController, "B lower -> Loading 3 -> home")


if __name__ == "__main__":
    board_main()

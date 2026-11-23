"""Run B1U..B6U -> down the ramp -> Loading 4 -> home. Console start only."""

try:
    from . import route_common as common
except ImportError:
    import route_common as common

TEST_PICKUP_BAY = 6
LEG_TIMEOUT_MS = 60000
# Provisional: reuse the existing bay duty on the slope; not a measured ramp setting.
RAMP_FOLLOW_DUTY = 0.60
PROFILE = {"name": "B upper", "rack": "B", "level": "U", "destination": "Loading 4"}


class CompetitionController(common.RouteController):
    def __init__(self, drive, clock, gripper, output=print,
                 test_pickup_bay=TEST_PICKUP_BAY, detector=None):
        profile = dict(PROFILE)
        profile.update(leg_timeout_ms=LEG_TIMEOUT_MS, ramp_duty=RAMP_FOLLOW_DUTY)
        common.RouteController.__init__(self, profile, drive, clock, gripper, output,
                                        test_pickup_bay, detector)


def run_route(pins, drive, clock, gripper, output=print, **options):
    return common.run_route(CompetitionController, pins, drive, clock, gripper, output, **options)


def board_main():
    common.board_main(CompetitionController, "B upper -> Loading 4 -> home")


if __name__ == "__main__":
    board_main()

import math
from typing import Optional


def polyline_length_m(points):
    return sum(math.hypot(later[0] - earlier[0], later[1] - earlier[1]) for earlier, later in zip(points, points[1:]))


def paid_out_estimate_m(installed, slack_factor, trail, pose) -> Optional[float]:
    if not installed or slack_factor < 1.0 or not trail or pose is None:
        return None
    last = trail[-1]
    along_the_trail = polyline_length_m(trail) + math.hypot(pose[0] - last[0], pose[1] - last[1])
    return slack_factor * along_the_trail


def status_text(installed):
    return 'installed=true' if installed else 'installed=false'

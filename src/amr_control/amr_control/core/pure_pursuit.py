"""Pure pursuit: steer along the circle that passes through a point ahead on the path.

A short look-ahead reacts fast but swings. A long one is smooth but cuts corners.
The look-ahead grows with speed, so the reaction time stays about the same.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PurePursuit:
    base_lookahead: float = 0.18    # m at standstill
    lookahead_time: float = 0.4     # s, extra look-ahead per m/s
    max_lookahead: float = 0.8

    def turn_rate(self, x, y, heading, speed, path):
        ahead = min(self.base_lookahead+self.lookahead_time*speed, self.max_lookahead)
        dx, dy = ahead, path.at(x+ahead)[0]-y
        side = -math.sin(heading)*dx+math.cos(heading)*dy
        return 2*speed*side/(dx*dx+dy*dy)

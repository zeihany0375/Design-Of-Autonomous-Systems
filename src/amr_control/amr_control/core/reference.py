"""The path between lanes: position, heading and curvature at any distance x."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Path:
    """y moves from y_from to y_to between x_start and x_start + length (track frame, metres)."""

    x_start: float
    length: float
    y_from: float
    y_to: float
    speed: float
    x_stop: float

    def at(self, x):
        """Return (y, heading, curvature).

        The quintic blend starts and ends with zero slope and zero curvature, so the
        steering never has to jump.
        """
        if self.length <= 0 or x >= self.x_start+self.length:
            return self.y_to, 0., 0.
        if x <= self.x_start:
            return self.y_from, 0., 0.
        u, shift = (x-self.x_start)/self.length, self.y_to-self.y_from
        y = self.y_from+shift*u**3*(10-15*u+6*u*u)
        slope = shift*30*u*u*(1-u)**2/self.length
        bend = shift*60*u*(1-u)*(1-2*u)/self.length**2
        return y, math.atan(slope), bend/(1+slope*slope)**1.5

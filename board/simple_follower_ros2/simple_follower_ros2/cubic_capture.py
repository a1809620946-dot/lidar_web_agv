"""Bounded forward cubic paths shared by line recapture and visual docking.

Coordinates are forward X, left Y, left-positive heading/curvature. These
paths constrain both endpoint position and heading; no reverse or stationary
rotation is used. Feasibility is checked over the whole path before motion.

Plan 112 S2: the analytic bounds used by :meth:`CubicCapture.feasible` are
exposed as small read-only helpers (``curvature_bound`` / ``heading_range`` /
``lateral_bound``) so the docking candidate search can run the *same*
conservative tests in a cheap first pass.  The bounds themselves are not
relaxed: ``feasible`` keeps its original limits and semantics.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CubicCapture:
    length: float
    y0: float
    slope: float
    a: float
    b: float

    @classmethod
    def between(cls, length, y0, heading0, y1, heading1):
        values = (length, y0, heading0, y1, heading1)
        if (not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                    and math.isfinite(v) for v in values)
                or length < .005 or max(abs(heading0), abs(heading1)) > .6):
            return None
        m0, m1 = math.tan(heading0), math.tan(heading1)
        shift = y1 - y0
        return cls(length, y0, m0, (3*shift/length-2*m0-m1)/length,
                   (m0+m1-2*shift/length)/(length*length))

    def at(self, x):
        x = max(0., min(self.length, x))
        y = self.y0 + self.slope*x + self.a*x*x + self.b*x*x*x
        slope = self.slope + 2*self.a*x + 3*self.b*x*x
        curvature = (2*self.a+6*self.b*x) / (1+slope*slope)**1.5
        return y, math.atan(slope), curvature

    def samples(self, count=25):
        return [(self.length*i/(count-1), *self.at(self.length*i/(count-1)))
                for i in range(count)]

    def curvature_bound(self):
        """Conservative upper bound of ``abs(curvature)`` over the whole path.

        The signed numerator ``2a+6b x`` is linear in x, so its maximum
        magnitude is at one of the endpoints; dividing by ``(1+slope^2)^1.5``
        can only reduce it.
        """
        return max(abs(2*self.a), abs(2*self.a+6*self.b*self.length))

    def heading_probes(self):
        """x positions where the path heading can reach an extremum."""
        probes = [0., self.length]
        if self.b:
            probes.append(max(0., min(self.length, -self.a/(3*self.b))))
        return probes

    def heading_range(self):
        """Conservative min/max heading (radians) over the whole path."""
        headings = [self.at(x)[1] for x in self.heading_probes()]
        return min(headings), max(headings)

    def lateral_bound(self):
        """Convex-hull bound of ``abs(Y(x))`` from the cubic Bezier controls."""
        end_y, end_h, _ = self.at(self.length)
        controls = (self.y0, self.y0+self.slope*self.length/3,
                    end_y-math.tan(end_h)*self.length/3, end_y)
        return max(abs(y) for y in controls)

    def feasible(self, *, curvature, heading, lateral=float('inf')):
        # Conservative analytic extrema bound the entire cubic, including
        # between the sampled points used for visibility projection.
        if self.curvature_bound() > curvature:
            return False
        if max(abs(value) for value in self.heading_range()) > heading:
            return False
        # The convex hull of the cubic Bezier control points contains Y(x).
        return self.lateral_bound() <= lateral

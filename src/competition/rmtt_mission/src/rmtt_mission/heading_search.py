"""Initial-heading search policy. This branch searches laterally from the start."""
import math

from .visual_servo import wrap


ROTATE_SEARCH = False


class HeadingSearch:
    def __init__(self, settings):
        self.speed = settings['search_lateral_command']
        self.leg_time = settings['search_leg_s']
        self.found = False
        self.direction = 1.0
        self.elapsed = 0.0
        self.first_leg = True
        self.last_time = None

    def observe(self, bearing, yaw, reference):
        self.found = True
        # If it disappears during return, scan first toward its last side in
        # the reference frame, then reverse. Do not restart rotation search.
        side = math.sin(wrap(yaw + bearing - reference))
        if abs(side) > 1e-6:
            self.direction = 1.0 if side > 0 else -1.0
        self.elapsed, self.first_leg, self.last_time = 0.0, True, None

    def pause(self):
        self.last_time = None

    def command(self, now, yaw, reference):
        if ROTATE_SEARCH and not self.found:
            return 0.0, 0.0, True
        dt = 0.0 if self.last_time is None else max(0.0, min(.2, now - self.last_time))
        self.last_time = now
        self.elapsed += dt
        duration = self.leg_time if self.first_leg else 2.0 * self.leg_time
        if self.elapsed >= duration:
            self.elapsed -= duration
            self.direction *= -1.0
            self.first_leg = False
        lateral = self.direction * self.speed
        # Search along reference left/right even while yaw is being restored.
        angle = wrap(yaw - reference)
        return math.sin(angle) * lateral, math.cos(angle) * lateral, False

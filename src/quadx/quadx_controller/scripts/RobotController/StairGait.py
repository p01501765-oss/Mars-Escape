"""Quasi-static stair gait for the known ME332 Gazebo course."""

import numpy as np


class StairGait:
    ORDER = (2, 0, 3, 1)
    DESCENT_ORDER = (0, 1, 2, 3)
    EDGES = (0., .5, 1., 2.5, 3., 3.5)
    LEVELS = (0., .1, .2, .3, .2, .1, 0.)
    SHIFT, SWING, SETTLE = 35, 70, 17
    DROP_EDGE_CLEARANCE = .10

    def __init__(self, stance, start_x, start_y, edges=None):
        self.compact_course = edges is not None
        self.contact_probe = .065 if edges is not None else .035
        if edges is not None:
            self.EDGES = edges
        self.descent_start = self.EDGES[3]
        self.feet = stance.T.copy()
        self.lane_y = self.feet[:, 1].copy() + start_y
        self.feet[:, :2] += [start_x, start_y]
        self.feet[:, 2] = [self.LEVELS[np.searchsorted(self.EDGES, x, side='right')]
                           for x in self.feet[:, 0]]
        self.body = np.array([start_x, start_y, .25 + self.feet[:, 2].mean()])
        self.phase = 0
        self.order = self.ORDER
        self.tick = 0
        self.wait = 0
        self.shift_ticks = self.SHIFT
        self.swing_ticks = self.SWING
        self.retried = False
        self.fault = None
        self.limit_descent_reach = False
        self.drop_edge = None

    @staticmethod
    def blend(start, end, fraction):
        s = np.clip(fraction, 0., 1.)
        return start + (end - start) * (s * s * (3 - 2 * s))

    def plan_shift(self, leg, measured_x):
        support = np.delete(self.feet, leg, axis=0)
        self.body_start = self.body.copy()
        self.body_goal = self.feet.mean(axis=0)
        self.body_goal[:2] = self.blend(self.body_goal[:2], support.mean(axis=0)[:2], .95)
        self.body_goal[2] = self.feet[:, 2].mean() + .25
        x_offset = measured_x - self.body[0]
        _, landing_z = self.landing(self.feet[leg, 0] + self.stride(measured_x) + x_offset)
        if self.near_descent(measured_x):
            # Keep the shift target inside the support triangle. For a front
            # swing the two rear contacts carry most of the nominal load.
            weights = (.26, .37, .37) if leg < 2 else (.32, .32, .36)
            self.body_goal[:2] = np.average(support[:, :2], axis=0, weights=weights)
            self.body_goal[2] -= .045
            if landing_z < min(support[:, 2]):
                self.body_goal[2] = min(self.body_goal[2], landing_z + .265)

    def plan_swing(self, leg, measured_x, measured_y):
        self.foot_start = self.feet[leg].copy()
        self.foot_goal = self.foot_start.copy()
        # The planned frame can drift relative to Gazebo as contacts slip.
        x_offset = measured_x - self.body[0]
        x, z = self.landing(self.foot_goal[0] + self.stride(measured_x) + x_offset)
        if self.compact_course:
            reach_x = self.body_goal[0] + x_offset + (.39 if leg < 2 else .06)
            if x > reach_x:
                x = reach_x
                for edge in self.EDGES:
                    if edge - .035 < x < edge + .05:
                        x = edge - .045
                z = self.LEVELS[np.searchsorted(self.EDGES, x, side='right')]
        self.foot_goal[0] = x - x_offset
        self.foot_goal[2] = z
        self.drop_edge = None
        if self.limit_descent_reach and z < self.foot_start[2]:
            tread = int(np.searchsorted(self.EDGES, x, side='right'))
            self.drop_edge = self.EDGES[tread - 1]
            self.foot_goal[0] = min(x, self.drop_edge + self.DROP_EDGE_CLEARANCE) - x_offset
        if self.near_descent(measured_x):
            target_y = self.lane_y[leg] - (measured_y - self.body[1])
            self.foot_goal[1] += np.clip(target_y - self.foot_goal[1], -.07, .07)
        self.apex = max(self.foot_start[2], self.foot_goal[2]) + .055

    def finish_touchdown(self, leg):
        self.feet[leg, 2] = self.foot_goal[2]
        self.wait = 0
        self.tick = 0
        self.phase += 1
        return (self.feet - self.body).T

    def landing(self, x):
        for edge in self.EDGES:
            if abs(x - edge) < .075:
                x = edge + (.075 if edge >= self.descent_start else .09)
                break
        return x, self.LEVELS[np.searchsorted(self.EDGES, x, side='right')]

    def near_descent(self, x):
        return x > self.descent_start - .5

    def stride(self, x):
        return .065 if self.near_descent(x) else .12

    @property
    def next_leg(self):
        return self.order[self.phase % len(self.order)]

    @property
    def swing_leg(self):
        return self.next_leg if self.tick > self.shift_ticks else None

    def step(self, moving, contacts, measured_x, measured_y):
        if not moving or self.fault or measured_x is None:
            return (self.feet - self.body).T
        if self.tick == 0 and measured_x > self.descent_start - .32 and self.order == self.ORDER:
            self.order = self.DESCENT_ORDER
            self.phase = 0
        leg = self.order[self.phase % len(self.order)]
        if self.tick == 0:
            descending = self.near_descent(measured_x)
            self.shift_ticks = 65 if descending else self.SHIFT
            self.swing_ticks = 95 if descending else self.SWING
            self.plan_shift(leg, measured_x)
            self.plan_swing(leg, measured_x, measured_y)
            self.retried = False
        if self.tick <= self.shift_ticks:
            self.body = self.blend(self.body_start, self.body_goal, self.tick / self.shift_ticks)
        elif self.tick <= self.shift_ticks + self.swing_ticks:
            s = (self.tick - self.shift_ticks) / self.swing_ticks
            if self.drop_edge is not None and leg < 2 and not self.retried:
                # Shift over the supporting side as the front foot clears the edge.
                shift = self.blend(0., 1., (s - .55) / .45)
                lateral = .055 if leg == 0 else -.055
                self.body[:2] = self.body_goal[:2] + shift * np.array([.130, lateral])
            self.feet[leg, :2] = self.blend(self.foot_start[:2], self.foot_goal[:2], (s - .25) / .5)
            if s <= .25:
                self.feet[leg, 2] = self.blend(self.foot_start[2], self.apex, s / .25)
            elif s >= .75:
                self.feet[leg, 2] = self.blend(self.apex, self.foot_goal[2], (s - .75) / .25)
            else:
                self.feet[leg, 2] = self.apex
        elif self.tick >= self.shift_ticks + self.swing_ticks + self.SETTLE:
            if contacts is None or not contacts[leg]:
                self.wait += 1
                # Lower the foot slowly to account for tracking and model error.
                probe_depth = .020 if self.near_descent(measured_x) else self.contact_probe
                self.feet[leg, 2] = self.foot_goal[2] - min(probe_depth, self.wait * .001)
                if self.wait >= round(probe_depth * 1000) + 15:
                    if not self.retried and self.foot_goal[2] != self.foot_start[2]:
                        # At a riser, retract above the higher tread and
                        # try once farther into the intended tread.
                        self.foot_start = self.feet[leg].copy()
                        extra = .025 if self.compact_course else .06
                        if self.drop_edge is None:
                            self.foot_goal[0] += extra
                        self.tick = self.shift_ticks + 1
                        self.wait = 0
                        self.retried = True
                    else:
                        self.fault = f'Foot {leg} did not report contact after landing'
                return (self.feet - self.body).T
            return self.finish_touchdown(leg)
        self.tick += 1
        return (self.feet - self.body).T

"""Quasi-static stair gait for the known ME332 Gazebo course."""

import numpy as np
from RoboticsUtilities.Transformations import roty


class StairGait:
    ORDER = (2, 0, 3, 1)
    DESCENT_ORDER = (0, 1, 2, 3)
    EDGES = (0., .5, 1., 2.5, 3., 3.5)
    LEVELS = (0., .1, .2, .3, .2, .1, 0.)
    SHIFT, SWING, SETTLE = 35, 70, 17
    DROP_EDGE_CLEARANCE = .10

    def __init__(self, stance, start_x, start_y, edges=None):
        self.compact_course = edges is not None
        if self.compact_course:
            self.SHIFT, self.SWING, self.SETTLE = 14, 26, 6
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

    @staticmethod
    def transfer(start, goal, tick, shift, swing):
        # Establish lateral support early, carry forward momentum through
        # lift and swing. Limit the uncompleted shift at liftoff to 12 mm.
        body = StairGait.blend(start, goal, tick / shift)
        travel = max(0., goal[0] - start[0])
        if travel > 0.:
            delayed = min(.45 * travel, .012)
            body[0] += delayed * (StairGait.blend(0., 1., tick / (shift + .80*swing))
                                  - StairGait.blend(0., 1., tick / shift))
        return body

    def plan_shift(self, leg, measured_x):
        support = np.delete(self.feet, leg, axis=0)
        self.body_start = self.body.copy()
        self.body_goal = self.feet.mean(axis=0)
        self.body_goal[:2] = self.blend(self.body_goal[:2], support.mean(axis=0)[:2], .62 if self.compact_course else .95)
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
        elif self.compact_course:
            lateral = self.lane_y[leg] - (measured_y - self.body[1])
            self.foot_goal[1] += np.clip(lateral - self.foot_goal[1], -.025, .025)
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
        if self.compact_course and not self.near_descent(measured_x) and not self.retried:
            self.body = self.transfer(self.body_start, self.body_goal, self.tick,
                                      self.shift_ticks, self.swing_ticks)
        elif self.tick <= self.shift_ticks:
            self.body = self.blend(self.body_start, self.body_goal, self.tick / self.shift_ticks)
        if self.shift_ticks < self.tick <= self.shift_ticks + self.swing_ticks:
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


class StairDescent:
    """Plan each transfer from the actual contacts on the known stair treads."""

    FOOT_RADIUS = .020
    LEVEL_TIMING = (35, 42)
    DROP_TIMING = (46, 49)
    SHIFT_TICKS, SWING_TICKS = LEVEL_TIMING
    CONTACT_TICKS = 8
    WAIT_TICKS = 125
    WEIGHTS = np.array([[.34, .33, .33], [.48, .26, .26], [.59, .205, .205],
                        [.38, .46, .16], [.38, .16, .46], [.26, .48, .26], [.26, .26, .48]])

    def __init__(self, edges, anchor, body, kinematics):
        self.edges = edges
        self.feet = anchor.copy()
        self.feet[:, 2] = self.support_height(anchor)
        self.body = np.array(body)
        self.pitch = 0.
        self.hips = np.array([[kinematics.bodyLength / 2, -kinematics.bodyWidth / 2],
                              [kinematics.bodyLength / 2, kinematics.bodyWidth / 2],
                              [-kinematics.bodyLength / 2, -kinematics.bodyWidth / 2],
                              [-kinematics.bodyLength / 2, kinematics.bodyWidth / 2]])
        self.hip_offset = kinematics.l2
        self.contact_trim = np.zeros(4)
        self.max_extension = np.hypot(kinematics.l3 + kinematics.l4 * np.cos(.83776),
                                      kinematics.l4 * np.sin(.83776)) - .014
        self.phase = 0
        self.tick = 0
        self.wait = 0
        self.stable = 0
        self.fault = None

    def surface(self, x):
        return np.asarray(StairGait.LEVELS)[np.searchsorted(self.edges, x, side='right')]

    def support_height(self, feet):
        # A sphere can still bear weight on the upper corner after its
        # center crosses the riser. Distinguish this from a lower landing.
        x, z = feet[:, 0], feet[:, 2]
        height = self.surface(x)
        r = self.FOOT_RADIUS
        for i, edge in enumerate(self.edges[3:], 3):
            dx = x - edge
            upper = StairGait.LEVELS[i]
            rim = (dx >= 0.) & (dx < r) & (z > (height + upper) / 2)
            height[rim] = upper - r + np.sqrt(r*r - dx[rim]**2)
        return height

    @property
    def leg(self):
        return StairGait.DESCENT_ORDER[self.phase % 4]

    def local_feet(self, feet, body, pitch):
        centers = feet + [0., 0., self.FOOT_RADIUS]
        return roty(pitch).T @ (centers - body).T

    def extension(self, feet, body, pitch):
        relative = self.local_feet(feet, body, pitch).T.copy()
        relative[:, :2] -= self.hips
        return self.local_extension(relative)

    def local_extension(self, relative):
        return np.sqrt(np.maximum(0., np.sum(relative**2, axis=-1) - self.hip_offset**2))

    def plan(self, measured):
        self.feet[:] = measured
        self.feet[:, 2] = self.support_height(measured)
        self.start_body = self.body.copy()
        self.start_pitch = self.pitch
        for offset in range(4):
            leg = StairGait.DESCENT_ORDER[(self.phase + offset) % 4]
            if self.plan_leg(leg):
                self.phase += offset
                return True
        return False

    def plan_leg(self, leg):
        self.start_foot = self.feet[leg].copy()
        if leg < 2 and self.start_foot[2] < .01 and self.feet[2:, 2].max() > .15:
            return False
        if leg < 2 and self.start_foot[0] > self.edges[-1] + .39 and self.feet[2:, 2].max() > .01:
            return False
        support = np.delete(self.feet, leg, axis=0)
        centers = self.WEIGHTS @ support[:, :2]
        if leg >= 2:
            # Keep weight on the opposite hind leg during double hind steps.
            centers = centers[self.WEIGHTS[:, 2] >= .33]
            centers[:, 0] -= .035
        mean_height = support[:, 2].mean()
        for stride in (.125, .095, .065, .040):
            target = self.start_foot + [stride, 0., 0.]
            if self.start_foot[2] > .29:
                target[1] = -.15 if leg % 2 == 0 else .15
                if leg < 2:
                    target[0] = max(target[0], min(self.edges[3] - .075, self.feet[2:, 0].max() + .33))
            else:
                target[1] = np.clip(target[1], -.15, .15)
            for edge in self.edges[3:]:
                if edge - .075 < target[0] < edge + .055:
                    target[0] = edge + .055
                    break
            target[2] = self.surface(target[0])
            drops = target[2] < self.start_foot[2]
            bias = np.array([self.body[0] + .04, self.body[1] * .4])
            if drops:
                edge = self.edges[np.searchsorted(self.edges, target[0], side='right') - 1]
                if leg < 2 and (self.feet[1 - leg, 0] < edge - .095
                               or self.feet[2:, 0].min() < edge - (.335 if edge == self.edges[3] else .425)):
                    # Shorten the fore-aft stance at the edge before dropping.
                    target[0] = edge - .075
                    target[2] = self.start_foot[2]
                    drops = False
                    if target[0] - self.start_foot[0] < .018:
                        return False
                elif leg >= 2 and self.feet[:2, 0].min() < edge + (.38 if edge == self.edges[-1] else .39):
                    # On the flat exit a 0.386 m lead already clears the shin.
                    # Avoid an extra front step that spreads the stance.
                    target[0] = edge - .065
                    target[2] = self.start_foot[2]
                    drops = False
                    if target[0] - self.start_foot[0] < .018:
                        return False
                else:
                    # The calf sweeps back from the foot toward the knee.
                    # Leave room for the shin above the upper corner.
                    target[0] = edge + (.175 if leg < 2 else .235)
                    target[1] = np.clip(target[1], -.115, .115)
                    bias[0] = max(bias[0], edge - (.14 if leg < 2 else .015))
                    bias[1] = 0.
            if drops and leg < 2:
                # Keep the base back on the first drop to avoid pitching over the lip.
                if self.start_foot[2] > .29:
                    centers[:, 0] -= .012
                bias[1] = .06 if leg == 0 else -.06
            order = np.argsort(np.linalg.norm(centers - bias, axis=1))
            feet_after = self.feet.copy()
            feet_after[leg] = target
            pitch = np.clip((feet_after[2:, 2].mean() - feet_after[:2, 2].mean()) * 1.1, -.13, .13)
            heights = ((.245, .235, .225, .255) if drops
                       else (.255, .235, .215, .195))
            if drops and feet_after[:, 2].max() < .01:
                # Keep the last knee above the ledge throughout the swing.
                # Return to the flat stance only after all feet touch down.
                # Bias the last transfer toward the planted front pair.
                # The folded arm shifts the actual load behind the base.
                centers[:, 0] = np.minimum(centers[:, 0] + .048, support[:2, 0].min() - .055)
                centers[:, 1] = .70 * centers[:, 1]
                heights = (.325, .315, .305)
            elif feet_after[:2, 2].min() < .29 and feet_after[:, 2].max() > .01:
                # Maintain the height of the front hips as the second foot
                # comes off the high side so the shin clears the riser.
                pitch = min(.22, pitch * 1.6)
                z_ref = feet_after[:2, 2].min() + .346 + .1934*np.sin(pitch)
                heights = [z_ref - mean_height + dz for dz in (0., -.01, -.02, -.03, -.04, -.05, -.06, -.07)]
            for i in order:
                for height in heights:
                    body = np.array([*centers[i], mean_height + height])
                    before = self.extension(self.feet, body, pitch)
                    after = self.extension(feet_after, body, pitch)
                    extension = np.concatenate((before, after))
                    if np.all((.12 < extension) & (extension < self.max_extension)):
                        self.body_goal, self.pitch_goal, self.target = body, pitch, target
                        return True
        return False

    def step(self, moving, measured, measured_body, world_from_body):
        if moving and measured is not None and not self.fault:
            self.advance(measured, measured_body, world_from_body)
        targets = self.feet.copy()
        swing = self.leg if self.tick > self.SHIFT_TICKS else None
        if measured is not None:
            gap = measured[:, 2] - self.support_height(measured)
            # If proportional tracking stalls on a split-level landing, slowly
            # extend the floating supports. Reset the trim at the next stance.
            if self.tick == 0:
                self.contact_trim.fill(0.)
            elif (moving and not self.fault and self.wait >= 12
                  and self.tick > self.SHIFT_TICKS + self.SWING_TICKS
                  and np.ptp(self.support_height(measured)) > .01):
                self.contact_trim += np.clip(.05 * (gap - .002), 0., .0003)
                self.contact_trim = np.minimum(self.contact_trim, .012)
            correction = np.clip(.8 * gap + self.contact_trim, 0., .025)
            if swing is not None:
                correction[swing] = 0.
            targets[:, 2] -= correction
        body = self.body
        if self.tick and self.target[2] < self.start_foot[2]:
            tracking_error = self.body - measured_body
            body = self.body + np.clip(.4 * tracking_error, [-.021, -.009, -.013], [.021, .009, .013])
        local = self.local_feet(targets, body, self.pitch)
        if swing is not None:
            # Place the swing foot in the observed body frame. The three
            # support legs still track the planned weight-transfer pose.
            center = targets[swing] + [0., 0., self.FOOT_RADIUS]
            local[:, swing] = world_from_body.T @ (center - measured_body)
        return local

    def advance(self, measured, measured_body, world_from_body):
        gap = measured[:, 2] - self.support_height(measured)
        if self.tick == 0 and not self.plan(measured):
            self.fault = 'No reachable touchdown with the current support feet'
            return
        leg = self.leg
        if self.tick == 0:
            # A change of level needs extra time to load the support triangle.
            self.dropping = self.target[2] < self.start_foot[2]
            self.SHIFT_TICKS, self.SWING_TICKS = self.DROP_TIMING if self.dropping else self.LEVEL_TIMING
        if self.tick < self.SHIFT_TICKS:
            s = (self.tick + 1) / self.SHIFT_TICKS
            if self.dropping:
                self.body = StairGait.blend(self.start_body, self.body_goal, s)
            else:
                self.body = StairGait.transfer(self.start_body, self.body_goal, self.tick + 1,
                                              self.SHIFT_TICKS, self.SWING_TICKS)
            self.pitch = StairGait.blend(self.start_pitch, self.pitch_goal, s)
        elif self.tick < self.SHIFT_TICKS + self.SWING_TICKS:
            supported = np.max(np.delete(np.abs(gap), leg)) < .018
            if self.tick == self.SHIFT_TICKS or self.wait or not supported:
                center = self.target + [0., 0., self.FOOT_RADIUS] - measured_body
                relative = world_from_body.T @ center
                relative[:2] -= self.hips[leg]
                reach = self.local_extension(relative)
                ready = supported and (self.target[2] >= self.start_foot[2] or reach < self.max_extension)
                if (self.tick == self.SHIFT_TICKS and supported and not ready and self.wait > 6
                        and self.body[2] > self.body_goal[2] - .012):
                    # Settle slightly lower on all four feet when yaw/slip
                    # consumes the nominal reach margin. Keep the knee limit.
                    self.body[2] -= .00045
                self.stable = self.stable + 1 if ready else 0
                if self.stable < self.CONTACT_TICKS:
                    self.wait += 1
                    if self.wait > self.WAIT_TICKS:
                        self.fault = (f'Foot {leg} cannot lift with gaps {gap.round(3).tolist()} m '
                                      f'and landing extension {reach:.3f} m')
                    return
                self.wait = self.stable = 0
            s = (self.tick - self.SHIFT_TICKS + 1) / self.SWING_TICKS
            if not self.dropping:
                self.body[0] = StairGait.transfer(self.start_body, self.body_goal, self.tick + 1,
                                               self.SHIFT_TICKS, self.SWING_TICKS)[0]
            self.feet[leg, :2] = StairGait.blend(self.start_foot[:2], self.target[:2], (s - .22) / .56)
            apex = max(self.start_foot[2], self.target[2]) + (.045 if leg < 2 else .036)
            self.feet[leg, 2] = (StairGait.blend(self.start_foot[2], apex, s / .22)
                                 if s < .5 else StairGait.blend(apex, self.target[2], (s - .78) / .22))
        else:
            on_tread = self.surface(measured[leg, 0]) == self.target[2]
            if self.target[2] < self.start_foot[2]:
                edge = self.edges[np.searchsorted(self.edges, self.target[0], side='right') - 1]
                on_tread = on_tread and measured[leg, 0] >= edge + self.FOOT_RADIUS
            planted = abs(measured[leg, 1]) < .425 and on_tread and np.max(np.abs(gap)) < .006
            self.stable = self.stable + 1 if planted else 0
            if self.stable == self.CONTACT_TICKS:
                self.tick = self.wait = self.stable = 0
                self.phase += 1
                return
            self.wait += 1
            # Do not jack the body off the other feet after landing.
            # Keep the original four-foot contact gate and timeout.
            probe = min(.024, self.wait * .00035)
            # On the flat platform a light preload on the diagonal foot
            # restores the opposite support. Suppress probing on split levels.
            if (np.ptp(self.support_height(measured)) > .01 and on_tread
                    and abs(gap[leg]) < .002 and (np.max(gap) >= .006 or self.contact_trim.any())):
                probe = 0.
            self.feet[leg, 2] = self.target[2] - probe
            if self.wait > self.WAIT_TICKS:
                self.fault = f'Foot {leg} did not establish support on the target tread; gaps {gap.round(3).tolist()} m'
        self.tick += 1

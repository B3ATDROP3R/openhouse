"""Causal shadow model. All distances in metres, time in seconds, world Y up."""
from collections import deque
from math import cos, exp, radians, sqrt
import numpy as np

UP = np.array([0., 1., 0.])
norm = np.linalg.norm


def bounded(v, maximum):
    return v * min(1., maximum / max(norm(v), 1e-9))


class Reference:
    """Flag suspicious references for diagnostics without censoring the score."""
    def __init__(self):
        self.previous = None
        self.until = -1.

    def check(self, s, floor=None):
        if not s.light:
            self.previous = None
            self.until = s.t + .25
            return 'missing'
        previous, self.previous = self.previous, s
        if not np.isfinite(s.p).all() or not np.isfinite(s.v).all():
            self.previous = None
            return 'invalid'
        if previous is not None:
            dt = s.t-previous.t
            if dt > .05:
                self.until = s.t + .25
            elif norm(s.p-previous.p-.5*dt*(previous.v+s.v)) > .045 + 2*dt:
                self.until = s.t + .25
                return 'jump'
        if floor is not None and s.p[1] < floor-.15:
            return 'below_floor'
        if norm(s.v) > 6:
            return 'speed'
        return 'settling' if s.t < self.until else 'ok'


class Heading:
    """Refit yaw after a space reset. Reject rotations in place and scale mismatch."""
    def __init__(self):
        self.pairs = deque(maxlen=80)
        self.matrix = None

    def add(self, t, head, hip):
        if self.matrix is not None or head is None:
            return
        if self.pairs:
            if t-self.pairs[-1][0] > .3:
                self.pairs.clear()
            elif t-self.pairs[-1][0] < .06:
                return
        self.pairs.append((t, complex(head[0],head[2]), complex(hip[0],hip[2])))
        if len(self.pairs) < 22:
            return
        _, a, b = zip(*self.pairs)
        # A rolling fit can drop old samples from a previous turn.
        a = np.array(a)-np.mean(a)
        b = np.array(b)-np.mean(b)
        if min(norm(a),norm(b)) < .095*sqrt(len(a)):
            return
        z = np.vdot(a,b)
        if abs(z) < .955*norm(a)*norm(b) or not .8 < norm(b)/norm(a) < 1.2:
            return
        c, s = (z/abs(z)).real, (z/abs(z)).imag
        self.matrix = np.array([[c,0,-s],[0,1,0],[s,0,c]])


class Leg:
    """Two equal links with a knee hinge. The pole is an estimated bend direction."""
    def __init__(self, hip, foot, lateral):
        self.floor = foot[1]
        self.offset = lateral
        self.length = .51*norm(foot-hip-lateral)
        self.pole = np.array([-lateral[2],0.,lateral[0]])
        self.pole /= max(1e-9,norm(self.pole))

    def solve(self, pelvis, target, turn=None):
        offset = self.offset if turn is None else turn @ self.offset
        forward = self.pole if turn is None else turn @ self.pole
        joint = pelvis+offset
        v = target-joint
        d = norm(v)
        axis = v/d if d > 1e-6 else -UP
        # Knee flexion range 0..150 degrees. Pick the knee in the bend plane.
        span = np.clip(d, 2*self.length*cos(radians(75)), 2*self.length)
        pole = forward - axis*(forward @ axis)
        if norm(pole) < 1e-6:
            pole = np.cross(axis, UP if abs(axis[1]) < .9 else [1.,0.,0.])
        height = sqrt(max(0., self.length**2 - (.5*span)**2))
        knee = joint + .5*span*axis + height*pole/norm(pole)
        return joint+span*axis, knee


class Inertial:
    """Short inertial bridge, integrating only device time with a rest hysteresis."""
    def __init__(self, anchor, steps=False):
        self.frame = anchor.optical @ anchor.imu.T
        self.origin = anchor.p.copy()
        self.velocity = bounded(anchor.v, 3.)
        self.previous = self.acceleration(anchor)
        self.last = anchor.device
        self.start = anchor.t
        self.point = self.origin.copy()
        self.rest = 0.
        self.still = False
        self.steps = steps
        self.segment = anchor.t
        self.support = False

    def acceleration(self, s):
        # Remove gravity before applying optical yaw, so optical tilt errors
        # cannot turn gravity into a permanent horizontal acceleration.
        return bounded(self.frame @ (s.imu @ s.accel - 9.81*UP), 35.)

    def step(self, s):
        dt = s.device-self.last
        if not s.ready or not 0 <= dt <= .06:
            return False
        if dt == 0:
            return True
        self.last = s.device
        a = self.acceleration(s)
        quiet = s.spin < .14 and norm(a) < .48
        if s.spin > .24 or norm(a) > .85:
            self.still = False
        self.rest = self.rest+dt if quiet else 0.
        if self.rest >= .10:
            self.still = True
        # A planted foot supplies a zero-velocity boundary. Only re-open
        # integration on a decisive lift after sustained rest.
        if self.steps and self.rest >= .16:
            self.support = True
        if self.support and not self.still:
            if norm(a) > 1.1 or s.spin > .45:
                self.segment = s.t
                self.velocity[:] = 0.
                self.support = False
        # Trapezoidal specific force, bounded speed, stronger damping after
        # the first swing. Do not start integrating again until a new anchor.
        age = s.t-self.segment
        if age <= .45:
            rate = .65 if age < .20 else 2.
            v = bounded((self.velocity + .5*dt*(self.previous+a))*exp(-dt*rate),4.)
            if self.still:
                v[:] = 0
            self.point += .5*dt*(self.velocity+v)
            self.velocity = v
        self.previous = a
        return True


class Body:
    def __init__(self, s, head, heading, leg=None, trusted=True):
        self.bridge = Inertial(s)
        self.foot = Inertial(s, steps=True) if leg is not None else None
        self.head = head
        self.heading = heading
        self.leg = leg
        self.trusted = trusted
        self.correction = np.zeros(3)
        self.point = s.p.copy()
        self.plant = None
        self.knee = None

    def step(self, s, head, pelvis=None, turn=None):
        b = self.bridge
        dt = s.device-b.last
        if not b.step(s):
            return False
        if self.foot is not None:
            if not self.foot.step(s):
                return False
            b = self.foot
        age = s.t-b.start
        target = np.zeros(3)
        if self.heading is not None and head is not None and self.head is not None:
            displacement = self.heading @ (head-self.head)
            if self.leg is None:
                # Lean and crouch move the eyes more than the pelvis. Only use
                # displacement outside a dead zone, after the inertial bridge.
                displacement[1] *= .5
                residual = displacement-(b.point-b.origin)
                length = norm(residual)
                target = residual*max(0.,1-.09/max(length,1e-9))
                target *= min(.65, max(0.,age-.35))
                target = bounded(target,.55)
        self.correction += (target-self.correction)*(1-exp(-dt/.18))
        point = b.point + self.correction
        leg = self.leg
        self.knee = None
        if leg is not None:
            if not b.still:
                self.plant = None
            floor = min(leg.floor, b.origin[1])
            if self.trusted and abs(point[1]-floor) < .07:
                if b.still and self.plant is None:
                    self.plant = point.copy()
                if self.plant is not None:
                    point = self.plant.copy()
                # Soft floor within the calibration uncertainty only.
                point[1] += min(.015, max(0.,floor-point[1]))*min(1.,age/.25)
            if pelvis is not None:
                ankle, self.knee = leg.solve(pelvis, point, turn)
                # A projection that would teleport a tracker indicates bad
                # geometry. Retain the inertial estimate and flag separately.
                if self.trusted and not b.still and norm(ankle-point) < .20:
                    point += bounded(ankle-point,.06)*min(1.,max(0.,age-.35))
                if norm(ankle-point) > .12:
                    self.plant = None
        self.point = point
        return True


class HeadMount:
    """Fit Quest displacement to an explicitly selected headset-mounted tracker.

    Quest position in the optical frame is p_tracker + R_tracker @ lever.
    Center the trajectories to cancel translation, then alternate yaw and
    mount-offset fits. Only prior observations can affect a prediction.
    """
    def __init__(self):
        self.samples = deque(maxlen=180)
        self.matrix = self.lever = self.translation = None
        self.last_fit = -1.
        self.bad_since = None

    def add(self, tracker, head):
        if head is None or tracker is None or not tracker.light:
            return None
        t = tracker.t
        error = None
        if self.matrix is not None:
            error = norm(tracker.p + tracker.optical @ self.lever -
                         self.matrix @ head - self.translation)
            if error < .09:
                self.bad_since = None
                return error
            if self.bad_since is None:
                self.bad_since = t
            if t-self.bad_since < .4:
                return error
            self.__init__()
        if self.samples and t-self.samples[-1][0] > .25:
            self.samples.clear()
        if self.samples and t-self.samples[-1][0] < .04:
            return error
        self.samples.append((t,head,tracker.p,tracker.optical))
        if len(self.samples) < 50 or t-self.last_fit < .35:
            return error
        self.last_fit = t
        _, a, b, r = zip(*self.samples)
        x = np.array(a)-np.mean(a,axis=0)
        y = np.array(b)-np.mean(b,axis=0)
        z = np.array(r)-np.mean(r,axis=0)
        n = len(x)
        if norm(x[:,[0,2]]) < .09*sqrt(n):
            return error
        design = z.reshape(-1,3)
        if np.linalg.svd(design,compute_uv=False)[-1] < .04*sqrt(n):
            return error
        adjusted = y
        for _ in range(8):
            cross = np.vdot(x[:,0]+1j*x[:,2], adjusted[:,0]+1j*adjusted[:,2])
            if abs(cross) < 1e-6:
                return error
            c, s = (cross/abs(cross)).real, (cross/abs(cross)).imag
            yaw = np.array([[c,0,-s],[0,1,0],[s,0,c]])
            lever = np.linalg.lstsq(design,(x @ yaw.T-y).reshape(-1),rcond=None)[0]
            adjusted = y + z @ lever
        if norm(lever) <= .35 and norm(adjusted-x @ yaw.T)/sqrt(n) < .025:
            self.matrix, self.lever = yaw, lever
            self.translation = np.mean(np.array(b)+np.array(r)@lever-np.array(a)@yaw.T,axis=0)
        return error

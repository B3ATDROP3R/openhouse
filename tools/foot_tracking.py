"""Personal calibration and contact constraints for recorded tracker data."""
from dataclasses import dataclass
import numpy as np
from body_prediction import Leg, bounded, norm, UP
from position_compare import rotation


def fit_pivot(rotations, positions, begin, end):
    """A fixed contact C obeys p0+R0*r = p1+R1*r. Fit r in sensor coordinates."""
    if len(begin) < 30:
        return None
    design = rotations[begin]-rotations[end]
    target = positions[end]-positions[begin]
    weights = np.ones(len(target))
    for _ in range(7):
        a = (design*weights[:, None, None]).reshape(-1, 3)
        b = (target*weights[:, None]).reshape(-1)
        offset, _, rank, sigma = np.linalg.lstsq(a, b, rcond=None)
        if rank < 3 or sigma[-1] < .025 or sigma[0] > 30*sigma[-1]:
            return None
        residual = norm_rows(design@offset-target)
        weights = np.minimum(1., .002/np.maximum(residual, 1e-9))
    if not .02 < norm(offset) < .22 or np.median(residual) >= .95*np.median(norm_rows(target)):
        return None
    return offset


def norm_rows(v):
    return np.linalg.norm(v, axis=-1)


@dataclass
class Profile:
    hip: str
    feet: dict
    height: float
    width: float
    pelvis_origin: np.ndarray

    @classmethod
    def learn(cls, training, hip):
        feet = [key for key in training if key != hip]
        if len(feet) != 2:
            raise ValueError('Need exactly two feet and a hip')
        # Only simultaneous, quiet, upright optical samples establish dimensions.
        stamps = training[hip][:,0]
        for x in training.values():
            stamps = np.intersect1d(stamps, x[:,0])
        h, a, b = [training[k][training[k][:,0].searchsorted(stamps)] for k in [hip, *feet]]
        ok = np.ones(len(h), dtype=bool)
        for x in (h, a, b):
            ok &= (x[:,3] == 1) & (x[:,4] == 1) & (x[:,22] < .22) & (norm_rows(x[:,8:11]) < .12)
        midpoint = .5*(a[:,5:8]+b[:,5:8])
        delta = h[:,5:8]-midpoint
        width = norm_rows(a[:,5:8]-b[:,5:8])
        ok &= (abs(a[:,6]-b[:,6]) < .09) & (delta[:,1] > .55) & (delta[:,1] < 1.3)
        ok &= (width > .12) & (width < .75) & (norm_rows(delta[:,[0,2]]) < .35)
        if ok.sum() < 50:
            raise ValueError('Need more quiet upright calibration frames with all trackers visible')
        i = np.flatnonzero(ok)[0]
        lateral = a[i,5:8]-b[i,5:8]
        lateral[1] = 0
        lateral /= norm(lateral)
        learned = {}
        for k, x, sign in zip(feet, (a,b), (1,-1)):
            # Fit effective reach, not individual anatomical bone lengths.
            stance = np.median(width[ok])
            height = np.median(h[ok,6]-x[ok,6])
            floor = np.median(x[ok,6])
            offset = sign*lateral*np.clip(stance*.25,.065,.115)
            leg = Leg(h[i,5:8],x[i,5:8],offset)
            leg.floor = floor
            leg.length = .51*np.hypot(height, stance*.5-norm(offset))
            leg.pole *= sign
            trace = training[k]
            use = (trace[:,3]==1) & (trace[:,4]==1) & (abs(trace[:,6]-floor)<.08)
            r = np.array([rotation(q) for q in trace[:,11:15]])
            j = np.searchsorted(trace[:,0],trace[:,0] + .105)
            start = np.flatnonzero(use & (j<len(trace)) & (trace[:,22]>.22)
                                  & (norm_rows(trace[:,8:11])<.45))
            bad = np.cumsum(~use)
            start = start[(bad[j[start]]==bad[start]) & (trace[j[start],0]-trace[start,0]<.14)]
            pivot = fit_pivot(r,trace[:,5:8],start,j[start])
            neutral = rotation(x[i,11:15])
            if pivot is not None and (neutral@pivot)[1] > -.015:
                pivot = None
            learned[k] = Foot(leg, neutral, pivot)
        return cls(hip, learned, float(np.median(delta[ok,1])), float(stance), rotation(h[i,11:15]).T)


@dataclass
class Foot:
    leg: Leg
    neutral: np.ndarray
    pivot: np.ndarray | None


class Contact:
    """Latch a fixed point during support, allow rotation, then release on lift."""
    def __init__(self, foot, anchor):
        self.foot = foot
        self.rotation = anchor.optical @ anchor.imu.T
        self.support = None
        self.state = 'free'
        self.last = anchor.device
        self.quiet = 0.
        self.shift = np.zeros(3)
        self.still = False
        self.acceleration = self.rotation @ (anchor.imu @ anchor.accel-9.81*UP)
        self.velocity = bounded(anchor.v,3.)
        self.step_start = anchor.device
        self.swing = anchor.p.copy()
        self.pending = np.zeros(3)
        self.resting = False
        if abs(anchor.p[1]-foot.leg.floor)<.07 and norm(anchor.v)<.08 and anchor.spin<.25:
            self.support = anchor.p + self.arm(anchor.optical)
            self.state = 'flat'

    def arm(self, rot):
        return rot@self.foot.pivot if self.foot.pivot is not None else np.zeros(3)

    def step(self, s):
        dt = max(0.,s.device-self.last)
        self.last = s.device
        rot = self.rotation@s.imu
        a = bounded(self.rotation @ (s.imu@s.accel-9.81*UP),35.)
        residual = norm(a)
        self.quiet = self.quiet+dt if residual < .65 and s.spin < .2 else 0.
        self.still = self.quiet >= .08
        # A zero-velocity boundary ends each stride. Estimate accumulated
        # displacement error from terminal velocity rather than integrating
        # drift into the next step. Never use a future rest observation.
        if self.resting and (residual > 1.0 or s.spin > .42):
            self.step_start = s.device
            self.resting = False
        elapsed = s.device-self.step_start
        if not self.resting and elapsed < .7:
            v = bounded(self.velocity + .5*dt*(self.acceleration+a),4.)
            self.swing += .5*dt*(self.velocity+v)
            self.velocity = v
        self.acceleration = a
        if self.still and not self.resting:
            if elapsed < .7:
                self.pending -= bounded(.5*elapsed*self.velocity,.12)
            self.velocity[:] = 0.
            self.resting = True
        correction = bounded(self.pending,.35*dt)
        self.swing += correction
        self.pending -= correction
        speed = norm(self.velocity)
        point = self.swing
        current = point+self.shift
        floor = self.foot.leg.floor
        if self.support is not None:
            candidate = self.support-self.arm(rot)
            if (residual>2.0 or s.spin>2.2 or speed>.42 or
                    norm(candidate-current)>.11 or abs(candidate[1]-floor)>.12):
                self.support = None
                self.state = 'free'
            else:
                rolling = s.spin > .18 and self.foot.pivot is not None
                tilt = (rot @ self.foot.neutral.T)[1,1]
                self.state = 'pivot' if rolling or (tilt < .97 and self.foot.pivot is not None) else 'flat'
                # Carry a bounded displacement into swing, avoiding a jump on unlock.
                self.shift = bounded(candidate-point,.08)
                return point+self.shift
        if self.quiet>.10 and speed<.10 and abs(current[1]-floor)<.065:
            self.support = current+self.arm(rot)
            self.state = 'flat'
        return current


def partial(point, origin, role, profile, peers, start, age, locked):
    """Only other trackers' optical poses are eligible during a target outage."""
    if age < .12 or locked:
        return point
    if role == profile.hip:
        # A common horizontal displacement of both feet gives a pelvis cue.
        if not all(k in peers and k in start for k in profile.feet):
            return point
        a,b = [peers[k].p-start[k].p for k in profile.feet]
        if norm(a-b)>.35 or min(norm(a),norm(b))<.12 or a@b <= 0:
            return point
        residual = origin+.5*(a+b)-point
        residual[1] = 0.
        return point + bounded(residual,.25)*min(.45, max(0.,age-.35))
    hip = peers.get(profile.hip)
    if hip is None or age < .45:
        return point
    # A leg reach bound is meaningful only in a supported upright stance.
    other = next(k for k in profile.feet if k != role)
    support = peers.get(other)
    if support is None or norm(support.v)>.12 or support.spin>.35:
        return point
    if abs(support.p[1]-profile.feet[other].leg.floor)>.09:
        return point
    if abs(hip.p[1]-support.p[1]-profile.height)>.2:
        return point
    leg = profile.feet[role].leg
    turn = hip.optical@profile.pelvis_origin
    ankle,_ = leg.solve(hip.p,point,turn)
    correction = ankle-point
    if norm(correction) > .25 or norm(correction) < .04:
        return point
    return point + bounded(correction,.08)*min(1.,age-.45)

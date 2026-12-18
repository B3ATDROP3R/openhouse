"""Shadow predictions in the Lighthouse world frame. No driver output."""
import csv
from collections import deque
from dataclasses import dataclass
from math import exp
import numpy as np
from body_prediction import Body, Heading, Leg, Reference, HeadMount

norm = np.linalg.norm
UP = np.array([0., 1., 0.])


def rotation(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def limit(v, maximum):
    return v * min(1., maximum/max(1e-9, norm(v)))


@dataclass
class Sample:
    t: float
    device: float
    ready: bool
    light: bool
    p: np.ndarray
    v: np.ndarray
    optical: np.ndarray
    imu: np.ndarray
    accel: np.ndarray
    spin: float

    @classmethod
    def parse(cls, line):
        fields = line.strip().split(',')
        x = np.array(fields[2:], dtype=float)
        if len(x) != 21 or not np.isfinite(x).all():
            raise ValueError('bad motion row')
        return fields[1], cls(float(fields[0]), x[0], bool(x[1]), bool(x[2]),
                              x[3:6], x[6:9], rotation(x[9:13]), rotation(x[13:17]),
                              x[17:20], x[20])


class Alignment:
    """Fit yaw from synchronized hip and headset trajectories, ignoring origins."""
    def __init__(self):
        self.samples = deque(maxlen=300)
        self.matrix = None

    def add(self, t, head, hip):
        if self.matrix is not None or (self.samples and t-self.samples[-1][0] < .05):
            return
        self.samples.append((t, head.copy(), hip.copy()))
        if len(self.samples) < 35:
            return
        a, b = [np.array([complex(p[i][0], p[i][2]) for p in self.samples]) for i in (1, 2)]
        a -= a.mean()
        b -= b.mean()
        if min(norm(a), norm(b)) < .13*np.sqrt(len(a)):
            return
        cross = np.vdot(a, b)
        if abs(cross) < .92*norm(a)*norm(b) or not .75 < norm(b)/norm(a) < 1.25:
            return
        c, s = (cross/abs(cross)).real, (cross/abs(cross)).imag
        self.matrix = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


class Prediction:
    def __init__(self, sample, head):
        self.start = sample.t
        self.device = sample.device
        self.origin = sample.p.copy()
        self.velocity = limit(sample.v, 3.)
        self.initial = self.velocity.copy()
        self.point = self.origin.copy()
        self.rotation = sample.optical @ sample.imu.T
        self.head = head
        self.plant = None
        self.still = 0.
        self.body = self.origin.copy()

    def step(self, s, head, hip=None, floor=None, reach=None):
        dt = s.device-self.device
        if not 0 <= dt <= .06 or not s.ready:
            return None
        self.device = s.device
        age = s.t-self.start
        acceleration = limit(self.rotation @ s.imu @ s.accel - UP*9.81, 35.)
        quiet = s.spin < .18 and norm(acceleration) < .75
        self.still = self.still + dt if quiet else 0.
        # Compare a short inertial bridge against holding still and velocity decay.
        coast = self.origin + self.initial*.12*(1-exp(-age/.12))
        v = limit((self.velocity + dt*acceleration)*exp(-dt/.65), 4.)
        if self.still > .09:
            v *= 0.
        delta = (v+self.velocity)*(.5*dt)
        self.velocity = v
        if age <= .45:
            self.point += delta
        self.body += delta
        relative = None
        if head is not None and self.head is not None:
            relative = self.origin + head-self.head
            if floor is None:
                self.body += (relative-self.body)*(1-exp(-dt/.15))
            elif self.plant is None:
                self.body += (relative-self.body)*(1-exp(-dt/.65))
        if floor is not None:
            if self.still > .09 and self.body[1] <= floor+.09 and self.plant is None:
                self.plant = self.body.copy()
                self.plant[1] = floor
            if not quiet:
                self.plant = None
            if self.plant is not None:
                self.body = self.plant.copy()
            self.body[1] = max(floor, self.body[1])
            if hip is not None:
                # Project onto the leg reach sphere intersected with the floor.
                self.body = hip + limit(self.body-hip, reach)
                self.body[1] = max(floor, self.body[1])
                if self.plant is not None and norm(self.plant-self.body) > .03:
                    self.plant = None
        return self.origin, coast, self.point, relative, self.body


class Comparison:
    def __init__(self, ids, stream, headset=None):
        if headset in ids:
            raise ValueError("The headset tracker must be separate from the body trackers")
        self.headset = headset
        self.mount = HeadMount()
        self.ids = ids
        self.align = Alignment()
        self.models = {}
        self.heading = Heading()
        self.references = {k: Reference() for k in ids}
        self.legs = {}
        self.hip = None
        self.candidate = None
        self.floor = {}
        self.reach = {}
        self.writer = csv.writer(stream)
        self.writer.writerow(['host_s','serial','role','age_s','optical','quest','planted'] +
                             [name+'_'+axis for name in ('lh','hold','coast','imu','head','body') for axis in 'xyz'] +
                             ['quality','heading','locked'] +
                             [name+'_'+axis for name in ('bridge','constrained','knee') for axis in 'xyz'] +
                             ['heading_source','mount_error_m'])

    def standing(self, t, samples):
        if self.hip or not all(k in samples and samples[k].light and samples[k].ready
                               and samples[k].spin < .2 and norm(samples[k].v) < .12 for k in self.ids):
            self.candidate = None
            return
        a, b, h = sorted(self.ids, key=lambda k: samples[k].p[1])
        p, q, r = [samples[k].p for k in (a, b, h)]
        if not (abs(p[1]-q[1]) < .10 and .12 < norm(p-q) < .8 and
                .55 < r[1]-q[1] < 1.3 and norm((r-(p+q)/2)[[0,2]]) < .45):
            self.candidate = None
            return
        if not self.candidate or self.candidate[0] != h:
            self.candidate = (h,t)
        if t-self.candidate[1] >= 1.5:
            lateral = p-q
            lateral[1] = 0
            lateral *= .09/norm(lateral)
            self.legs = {a: Leg(r,p,lateral), b: Leg(r,q,-lateral)}
            # The feet define a lateral line, but not which side is left.
            self.legs[b].pole = self.legs[a].pole.copy()
            self.pelvis_origin = samples[h].optical.T
            self.hip = h
            self.floor = {a:p[1], b:q[1]}
            self.reach = {k:norm(r-samples[k].p)+.07 for k in (a,b)}
            self.models.clear()

    def frame(self, t, samples, head):
        self.standing(t, samples)
        mount_error = self.mount.add(samples.get(self.headset), head)
        hip = samples.get(self.hip)
        quality = {k:self.references[k].check(samples[k],self.floor.get(k))
                   for k in self.ids if k in samples}
        if hip and quality[self.hip] == 'ok':
            self.heading.add(t,head,hip.p)
        # Learn only before a headset-assisted evaluation window begins.
        if head is not None and hip and hip.light and self.align.matrix is None:
            self.align.add(t, head, hip.p)
            if self.align.matrix is not None:
                self.models.clear()
        aligned = self.align.matrix @ head if head is not None and self.align.matrix is not None else None
        center = pelvis = turn = None
        for k in sorted(self.ids, key=lambda key: key != self.hip):
            s = samples.get(k)
            if not s or not s.ready:
                self.models.pop(k, None)
                continue
            m = self.models.get(k)
            if m is None or (t-m.start >= 3 and s.light):
                if not s.light:
                    continue
                m = self.models[k] = Prediction(s, aligned)
                # Snapshot the alignment at the anchor. Subsequent optical
                # samples may train the NEXT window only.
                heading = self.mount.matrix
                m.source = 'mount'
                if heading is None:
                    heading = self.heading.matrix if self.heading.matrix is not None else self.align.matrix
                    m.source = 'hip' if heading is not None else 'none'
                m.enhanced = Body(s, head, heading, self.legs.get(k), quality[k] == 'ok')
            estimates = m.step(s, aligned, center, self.floor.get(k), self.reach.get(k))
            if estimates is None:
                del self.models[k]
                continue
            enhanced = m.enhanced
            # Never use a hip anchor newer than this foot window.
            hip_model = self.models.get(self.hip)
            joint = pelvis if hip_model and hip_model.start <= m.start else None
            if not enhanced.step(s, head, joint, turn):
                del self.models[k]
                continue
            if k == self.hip:
                center = m.body
                pelvis = enhanced.point
                turn = enhanced.bridge.frame @ s.imu @ self.pelvis_origin
            role = 'hip' if k == self.hip else 'foot' if k in self.floor else 'unknown'
            row = [t,k,role,round(t-m.start,5),int(s.light),int(estimates[3] is not None),int(m.plant is not None)]
            for v in (s.p if s.light else None, *estimates):
                row.extend(['']*3 if v is None else np.round(v,6))
            row.extend([quality[k], int(enhanced.heading is not None and head is not None
                                        and enhanced.head is not None), int(enhanced.plant is not None)])
            for v in (enhanced.bridge.point, enhanced.point, enhanced.knee):
                row.extend(['']*3 if v is None else np.round(v,6))
            row.extend([m.source, mount_error])
            self.writer.writerow(row)

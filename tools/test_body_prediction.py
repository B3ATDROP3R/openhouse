import io
import unittest
from math import sin, cos
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from body_prediction import Body, HeadMount, Heading, Inertial, Leg, Reference, UP
from position_compare import Comparison, Sample
from record_positions import Head


def sample(t, pos=(0., 0., 0.), accel=UP*9.81):
    return Sample(t, t, True, True, np.array(pos), np.zeros(3), np.eye(3),
                  np.eye(3), accel, 0.)


def yaw(a):
    return np.array([[cos(a),0,-sin(a)], [0,1,0], [sin(a),0,cos(a)]])


class BodyTests(unittest.TestCase):
    def test_irregular_device_clock(self):
        a = UP*9.81 + [2.,0.,0.]
        b = Inertial(sample(0, accel=a))
        for t in [.01,.013,.033,.033,.05,.097,.10]:
            self.assertTrue(b.step(sample(t, accel=a)))
        self.assertAlmostEqual(b.point[0], .01, delta=.0005)
        self.assertFalse(b.step(sample(.25)))

    def test_gravity_before_optical_rotation(self):
        s = sample(0)
        s.optical = np.roll(np.eye(3),1,axis=0)
        b = Inertial(s)
        for i in range(1,40):
            b.step(sample(.01*i))
        np.testing.assert_allclose(b.point, np.zeros(3))

    def test_plant_and_late_lift(self):
        leg = Leg(np.array([0,1.,0]),np.zeros(3),np.array([.09,0,0]))
        model = Body(sample(0),None,None,leg)
        for i in range(1,70):
            model.step(sample(i*.01),None)
        self.assertIsNotNone(model.plant)
        for i in range(70,80):
            model.step(sample(i*.01,accel=UP*9.81+[3.,0.,0.]),None)
        self.assertIsNone(model.plant)
        self.assertGreater(model.point[0], .01)
        self.assertEqual(model.bridge.point[0], 0.)

    def test_leg_lengths_and_limits(self):
        hip = np.array([0.,.9,0.])
        leg = Leg(hip,np.zeros(3),np.array([.09,0,0]))
        turn = yaw(.9)
        root = hip+turn@leg.offset
        for target in (np.zeros(3), root, np.array([2.,0,0])):
            end, knee = leg.solve(hip,target,turn)
            self.assertAlmostEqual(np.linalg.norm(knee-root),leg.length)
            self.assertAlmostEqual(np.linalg.norm(knee-end),leg.length)
            self.assertGreaterEqual(np.linalg.norm(end-root), .51*leg.length)

    def test_no_future_optical_correction(self):
        b = Body(sample(0),np.zeros(3),np.eye(3))
        for i in range(1,120):
            s = sample(i*.01,[100.,10.,0.])
            s.optical = yaw(.2*i)
            b.step(s,np.array([.05,0,0]))
        np.testing.assert_allclose(b.point, np.zeros(3))

    def test_reference_flags(self):
        r = Reference()
        self.assertEqual(r.check(sample(0)), 'ok')
        self.assertEqual(r.check(sample(.01,[2.,0.,0.])), 'jump')
        self.assertEqual(r.check(sample(.02,[2.,0.,0.])), 'settling')
        self.assertEqual(r.check(sample(.5,[0.,-1.,0.]),0.), 'below_floor')
        s = sample(.6)
        s.light = False
        self.assertEqual(r.check(s), 'missing')

    def test_mount_fit_and_slip(self):
        m = HeadMount()
        turn = yaw(.75)
        lever = np.array([.05,.01,-.09])
        offset = np.array([.4,-.2,1.3])
        for i in range(220):
            t = i*.05
            head = np.array([sin(t), .3*cos(t), cos(t)])
            r = yaw(sin(t*3)) @ np.roll(yaw(cos(t*2)), (1,1),axis=(0,1))
            s = sample(t,turn@head+offset-r@lever)
            s.optical = r
            m.add(s,head)
        np.testing.assert_allclose(m.matrix, turn, atol=.005)
        np.testing.assert_allclose(m.lever, lever, atol=.005)
        for i in range(12):
            m.add(sample(12+i*.05,[5.,5.,5.]),head)
        self.assertIsNone(m.matrix)

    def test_epoch_reset(self):
        with TemporaryDirectory() as d:
            path = Path(d)/'head'
            path.write_text('1,0,0,0,0,1\n2,1,1,0,0,1\n')
            c = Comparison(['a','b','c'],io.StringIO())
            h = Head(path)
            try:
                h.read(1,c)
                c.mount.matrix = c.heading.matrix = np.eye(3)
                c.models['a'] = object()
                h.read(2,c)
                self.assertFalse(c.models)
                self.assertIsNone(c.mount.matrix)
                self.assertIsNone(c.heading.matrix)
            finally:
                h.stream.close()

    def test_insufficient_motion(self):
        h, m = Heading(), HeadMount()
        for i in range(200):
            h.add(.1*i,np.zeros(3),np.zeros(3))
            m.add(sample(.1*i),np.zeros(3))
        self.assertIsNone(h.matrix)
        self.assertIsNone(m.matrix)
        with self.assertRaises(ValueError):
            Comparison(['a','b','c'],io.StringIO(),headset='b')

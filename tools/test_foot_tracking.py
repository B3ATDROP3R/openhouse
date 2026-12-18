import unittest
import numpy as np
from body_prediction import Leg, UP
from foot_tracking import fit_pivot, partial, Contact, Profile, Foot
from replay_contacts import align_raw, Window
from test_body_prediction import sample, yaw


class ContactTests(unittest.TestCase):
    def setUp(self):
        self.foot = Foot(Leg(UP,np.zeros(3),np.array([.1,0,0.])),np.eye(3),np.array([0,-.08,.03]))
        self.profile = Profile('h',{'a':self.foot, 'b':self.foot},1.,.4,np.eye(3))

    def test_calibrate_fixed_pivot(self):
        rot = np.array([yaw(t) @ np.roll(yaw(np.sin(t*2)),(1,1),axis=(0,1))
                        for t in np.arange(0,6,.03)])
        point = UP-rot@self.foot.pivot
        i = np.arange(len(rot)-5)
        np.testing.assert_allclose(fit_pivot(rot,point,i,i+5),self.foot.pivot,atol=1e-8)
        self.assertIsNone(fit_pivot(rot*0,point,i,i+5))

    def test_no_sliding_during_pivot(self):
        contact = Contact(self.foot,sample(0))
        for i in range(1,30):
            s = sample(.004*i)
            s.imu = yaw(i*.004)
            s.spin = 1.
            predicted = contact.step(s)
            np.testing.assert_allclose(predicted+s.imu@self.foot.pivot,self.foot.pivot,atol=1e-8)
            self.assertEqual(contact.state,'pivot')
        contact.step(sample(.12,accel=UP*14))
        self.assertEqual(contact.state,'free')

    def test_no_peer_no_constraint(self):
        a = np.array([0.,-.15,0.])
        peers = {'h':sample(0,UP),'b':sample(0)}
        for visible,lock in [({},False),({'h':peers['h']},False),(peers,True)]:
            np.testing.assert_equal(partial(a,a,'a',self.profile,visible,{},1.,lock),a)
        self.assertGreater(partial(a,a,'a',self.profile,peers,{},1.,False)[1],a[1])

    def test_reject_stale_or_mismatched_trace(self):
        raw = np.zeros((3,12))
        motion = np.zeros((1,23))
        motion[0,3] = 1
        raw[:,2] = [0.,.004,.008]
        self.assertEqual(align_raw(motion,raw)[0],0)
        motion[0,19] = 2.
        with self.assertRaises(ValueError):
            align_raw(motion,raw)
        with self.assertRaises(ValueError):
            align_raw(motion,raw[::-1])

    def test_use_intermediate_acceleration_without_optical_target(self):
        w = Window('h',self.profile,sample(0),None,None,True,{},0)
        raw = np.zeros((4,12))
        raw[:,2] = np.arange(4)*.004
        raw[:,3:5] = 1.
        raw[:,9] = 9.81
        raw[1:3,8] = 2.
        last = sample(.012,[999.,999.,999.])
        self.assertTrue(w.step(last,None,raw,3))
        self.assertGreater(w.point[0],0)
        self.assertLess(w.point[0],.001)
        self.assertAlmostEqual(w.point[1],0)

    def test_calibration_uses_simultaneous_standing_samples(self):
        def trace(x,y):
            r = np.zeros((120,23))
            r[:,0] = np.arange(len(r))*.01
            r[:,3:5] = 1
            r[:,5:7] = [x,y]
            r[:,11] = 1
            return r
        tracks = {'a':trace(-.22,.08),'b':trace(.22,.08),'h':trace(0,.95)}
        profile = Profile.learn(tracks,'h')
        self.assertAlmostEqual(profile.width,.44)
        self.assertAlmostEqual(profile.height,.87)
        self.assertIsNone(profile.feet['a'].pivot)
        tracks['a'][:,4] = 0
        with self.assertRaises(ValueError):
            Profile.learn(tracks,'h')

    def test_assistance_does_not_jump_or_contaminate_blackout(self):
        peers = {k:sample(0) for k in ('a','b')}
        w = Window('h',self.profile,sample(0),None,None,True,peers,0)
        shifted = {k:sample(0,[.3,0.,0.]) for k in peers}
        w.result(1,peers)
        assisted = w.result(1.01,shifted)[-1]
        self.assertGreater(assisted[0],0)
        self.assertLessEqual(assisted[0],.004501)
        self.assertEqual(w.point[0],0)
        self.assertAlmostEqual(w.result(1.02,{})[-1][0],0)

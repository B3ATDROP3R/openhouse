import io
import unittest
from position_compare import Alignment, Comparison, Prediction, Sample, UP, np


def sample(t, p, a=UP*9.81):
    return Sample(t,t,True,True,np.array(p,dtype=float),np.zeros(3),np.eye(3),np.eye(3),a,0.)


class Positions(unittest.TestCase):
    def test_acceleration_and_gap(self):
        m = Prediction(sample(0, [0,0,0]), None)
        for i in range(1,21):
            m.step(sample(i*.01,[99,99,99],UP*9.81+[2,0,0]), None)
        self.assertTrue(.03 < m.point[0] < .05)
        self.assertIsNone(m.step(sample(.4,[0,0,0]), None))

    def test_head_alignment(self):
        a = Alignment()
        for i in range(100):
            a.add(i*.06,np.array([i*.02,1,0]),np.array([2,0,i*.02]))
        np.testing.assert_allclose(a.matrix @ [1,0,0],[0,0,1],atol=1e-6)

    def test_floor_and_hip(self):
        c = Comparison(['a','b','h'],io.StringIO())
        for i in range(180):
            t = i*.01
            c.frame(t,{'a':sample(t,[-.2,0,0]),'b':sample(t,[.2,0,0]),'h':sample(t,[0,1,0])},None)
        self.assertEqual(c.hip,'h')
        self.assertIsNotNone(c.models['a'].plant)
        self.assertAlmostEqual(c.models['a'].body[1],0)
        m = c.models['a']
        m.step(sample(1.8,[0,0,0]),None,np.array([2.,1.,0]),0,1.1)
        self.assertLessEqual(np.linalg.norm(m.body-[2,1,0]),1.100001)

    def test_no_lighthouse_leak(self):
        m = Prediction(sample(0,[0,1,0]), np.zeros(3))
        for i in range(1,50):
            s = sample(i*.01,[100,100,100])
            hold, coast, imu, relative, body = m.step(s,np.array([.2,0.,0.]))
        self.assertTrue(.15 < body[0] < .2)
        self.assertEqual(imu[0],0)
        self.assertEqual(relative[0],.2)

    def test_walk_replay(self):
        import csv
        import tempfile
        from pathlib import Path
        from record_positions import run
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            with (path/'motion').open('w') as m, (path/'quest').open('w') as q:
                for i in range(850):
                    t = i/100
                    x = max(0., t-2)*.32
                    print(t, 0, 0, 1.6, x, 1, sep=',',file=q)
                    for key, offset, y in [('a',-.2,.1),('b',.2,.1),('h',0,1)]:
                        # Suppress reference for part of the test and check that
                        # predictions continue without scoring missing positions.
                        print(t,key,t,1,int(not 500 <= i < 550),x+offset,y,0,
                              .32 if i>200 else 0,0,0,1,0,0,0,1,0,0,0,0,9.81,0,0,sep=',',file=m)
            run(path/'motion',path/'quest',path/'results',['a','b','h'])
            with (path/'results').open() as f:
                rows = list(csv.DictReader(f))
            missing = [r for r in rows if r['optical']=='0' and r['role']=='hip']
            self.assertEqual(len(missing),50)
            self.assertTrue(all(r['lh_x']=='' and r['quest']=='1' for r in missing))
            self.assertAlmostEqual(float(missing[-1]['head_x']),.32*3.49,places=4)
            self.assertTrue(any(r['planted']=='1' for r in rows))

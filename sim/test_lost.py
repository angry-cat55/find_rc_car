import math
import unittest
from rc_prediction import LostPath, StaticGrid

class TestLost(unittest.TestCase):
    def setUp(self):
        self.grid = StaticGrid(100,100,.05,(-2,-2,0),[0]*10000,.22)
        self.r = (-.5,0,0)
        self.p = LostPath()

    def run_frame(self,t,xy=None,**kw):
        return self.p.frame(t,xy,self.r,self.grid,healthy=True,**kw)

    def feed(self,w=0,s=.3,n=11):
        for i in range(n):
            t=i/10
            xy=(s*t,0) if not w else (s*math.sin(w*t)/w,s*(1-math.cos(w*t))/w)
            self.run_frame(t,xy)

    def test_straight(self):
        self.feed()
        self.assertEqual(self.run_frame(1.5).state,'HOLD')
        result=self.run_frame(1.7)
        self.assertEqual(result.forecast.model,'CV')
        self.assertAlmostEqual(result.path[-1][0],1.2)
        self.r=(.68,0,0)
        self.assertLess(len(self.run_frame(1.8).path),len(result.path))
        self.assertEqual(self.run_frame(1.9,blocked=True).state,'SEARCH')

    def test_turns(self):
        for w in (-1,1):
            self.p.reset()
            self.feed(w,n=19)
            f=self.run_frame(2.5).forecast
            self.assertEqual(f.model,'CTRV')
            self.assertAlmostEqual(f.turn_rad_s,w,places=2)

    def test_reacquire(self):
        self.feed()
        self.run_frame(1.7)
        self.assertFalse(self.run_frame(1.8,(.54,0)).path)
        self.assertEqual(self.run_frame(1.9,(.57,0)).state,'TRACKING')
        self.assertIsNone(self.p.pursuit)

    def test_stop(self):
        self.feed(s=0)
        self.assertEqual(self.run_frame(1.7).state,'SEARCH')

    def test_fault_and_age(self):
        self.feed()
        self.assertEqual(self.run_frame(9.1).reason,'expired')
        self.p.reset()
        self.feed()
        self.assertEqual(self.p.frame(1.7,None,self.r,self.grid,healthy=False).state,'HOLD')
        self.assertIsNone(self.p.motion.last)

    def test_wall(self):
        data=[0]*10000
        for row in range(100):
            data[row*100+56]=100
        self.grid=StaticGrid(100,100,.05,(-2,-2,0),data,.22)
        self.feed()
        path=self.run_frame(1.7).path
        self.assertTrue(path)
        self.assertLess(path[-1][0],.8)

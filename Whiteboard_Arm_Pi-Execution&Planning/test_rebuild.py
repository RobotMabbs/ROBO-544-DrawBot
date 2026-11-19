import math
import tempfile
import unittest
from dataclasses import replace

from arm import Arm,LINK1,BRACKET_WIDTH,PARALLEL_ROD,SIDE,NOMINAL_FOREARM
from planner import bspline,plan
from settings import Settings,M1_DIR,M1_STEP,M1_EN,M2_DIR,M2_STEP,M2_EN
from motion_plan import RatePlanner
from pi_worker import make_step_wave

class GeometryTests(unittest.TestCase):
    def test_wiring_fixed(self):
        self.assertEqual((M1_DIR,M1_STEP,M1_EN),(13,19,12))
        self.assertEqual((M2_DIR,M2_STEP,M2_EN),(24,18,4))
    def test_physical_dimensions(self):
        self.assertEqual(LINK1,PARALLEL_ROD)
        self.assertAlmostEqual(BRACKET_WIDTH,2.)
        self.assertAlmostEqual(SIDE*25.4,13.29)
        self.assertAlmostEqual(NOMINAL_FOREARM*25.4+50.84,math.sqrt(232.28**2-13.29**2))
    def test_home_at_collision(self):
        for mode in (1,8):
            a=Arm(mode)
            self.assertTrue(a.permitted((0,0),drawing=False))
            self.assertFalse(a.permitted((0,0),drawing=True))
            self.assertFalse(a.permitted((1,0)))
            self.assertTrue(a.permitted((0,1)))
    def test_clockwise_axis_directions(self):
        a=Arm(1)
        main=a.angles((1,0));fore=a.angles((0,1))
        self.assertGreater(main[0],0)
        self.assertGreater(fore[1],34.575)
        self.assertAlmostEqual(main[1],34.57512606)
        self.assertAlmostEqual(fore[0],0.)
        self.assertEqual(a.output_deg_step,.45)
        self.assertEqual(Arm(8).output_deg_step,.05625)
    def test_parallel_rod_closure(self):
        a=Arm(8)
        for s in ((0,0),(-5,200),(10,700)):
            v=a.shape(s)
            self.assertAlmostEqual(math.dist(v['O'],v['J']),8,places=6)
            self.assertAlmostEqual(math.dist(v['A'],v['B']),8,places=6)
            self.assertAlmostEqual(math.dist(v['O'],v['A']),2,places=6)
            self.assertAlmostEqual(math.dist(v['J'],v['B']),2,places=6)
    def test_inverse_forward(self):
        for mode in (1,8):
            a=Arm(mode)
            a.inner_workspace()
            for p in ((18,10),(17,11),(20,9)):
                try:s=a.ik(*p)
                except ValueError:continue
                self.assertLess(math.dist(p,a.tip(*s)),.25 if mode==1 else .05)
    def test_workspace_is_true_half(self):
        a=Arm(1);full,inner=a.inner_workspace()
        self.assertLessEqual(inner.width,full.width*.5+.1)
        self.assertLessEqual(inner.height,full.height*.5+.1)
        for x in [inner.left,inner.center[0],inner.right]:
            for y in [inner.top,inner.center[1],inner.bottom]:
                self.assertTrue(a.valid_tip(x,y))
    def test_cw_polarity_is_config_not_swap(self):
        s=Settings();s.dir_high_for_cw_m1=False
        self.assertFalse(s.dir_high_for_cw_m1)
        self.assertEqual((s.microsteps,s.pen_up_deg,s.pen_down_deg),(8,110.,90.))
    def test_mode_scales_rates(self):
        s=Settings();orig=s.max_rate
        s.set_mode(1)
        self.assertAlmostEqual(s.max_rate,orig/8)
        s.set_mode(8)
        self.assertAlmostEqual(s.max_rate,orig)

class PlannerTests(unittest.TestCase):
    def square(self,arm):
        arm.inner_workspace()
        cx,cy=arm.inner_box.center
        return [[(cx-1.5,cy-1),(cx+1.5,cy-1),
                 (cx+1.5,cy+1),(cx-1.5,cy+1),(cx-1.5,cy-1)]]
    def test_uniform_cubic_bspline_is_smooth(self):
        curve=bspline([(0,0),(1,0),(1,1),(2,1)],.05)
        self.assertEqual(curve[0],(0,0))
        self.assertEqual(curve[-1],(2,1))
        self.assertGreater(len(curve),10)
        self.assertTrue(all(math.isfinite(v) for p in curve for v in p))
    def test_discrete_output_and_safety_both_modes(self):
        for mode in (1,8):
            arm=Arm(mode)
            p=plan(arm,self.square(arm))
            self.assertTrue(p.moves)
            self.assertTrue(all(isinstance(m[0],int) and isinstance(m[1],int)
                                for m in p.moves))
            self.assertEqual(tuple(p.moves[-1][:2]),(0,0))
            self.assertTrue(any(m[2] for m in p.moves))
            pos=(0,0)
            for m in p.moves:
                end=tuple(m[:2]);self.assertTrue(arm.edge_ok(pos,end,bool(m[2])))
                pos=end
    def test_drawn_points_are_actual_grid(self):
        arm=Arm(1)
        planned=plan(arm,self.square(arm))
        for m in planned.moves:
            self.assertAlmostEqual(m[3],arm.tip(m[0],m[1])[0])
            self.assertAlmostEqual(m[4],arm.tip(m[0],m[1])[1])
    def test_actual_gpio_wave_counts(self):
        wave,counts,duration=make_step_wave((0,0),(12,7),0,12,12,.4,
                                          v_start=0.,v_end=0.,accel=220.,rate_cap=280.)
        self.assertEqual(counts,(12,7))
        self.assertEqual(len(wave),24)
        self.assertTrue(duration>0)
        self.assertGreater(wave[1].pulse_delay,wave[11].pulse_delay)
    def test_stop_at_motor_reversal(self):
        moves=[[12,2,True,18.,10.],[10,8,True,18.1,10.2]]
        r=RatePlanner(peak=120,accel=100,jerk=200)
        r.prepare(moves)
        self.assertEqual(r.entry[1],0.)

if __name__=='__main__':unittest.main(verbosity=2)

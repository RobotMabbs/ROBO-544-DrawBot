"""Whiteboard geometry and exact integer motor-step lattice.

Coordinates are inches, X RIGHT, Y DOWN. From each motor's front/shaft face,
clockwise shaft rotation is positive. The two 4:1 OPEN-belt drives rotate
output links in the same viewed direction as their motor shafts.

Two 8in parallel rods with equal 2in input/forearm cranks form the ideal
parallelogram. The main output angle and absolute forearm output angle are
INDEPENDENT at the top. The elbow itself is passive. Pen tip includes CAD
offset of 50.84mm forward and 13.29mm perpendicular to the forearm.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from functools import lru_cache
from settings import *

MM_PER_IN=25.4
FORWARD=(math.sqrt(PIVOT_TO_MARKER_MM**2-PEN_PERP_MM**2))/MM_PER_IN
# Equivalent nominal elbow->E length = FORWARD - PEN_ALONG_MM/MM_PER_IN.
NOMINAL_FOREARM=FORWARD-PEN_ALONG_MM/MM_PER_IN
SIDE=PEN_PERP_MM/MM_PER_IN
EFF_RADIUS=math.hypot(FORWARD,SIDE)
PHASE=math.atan2(SIDE,FORWARD)

@dataclass(frozen=True)
class Box:
    left:float;top:float;right:float;bottom:float
    @property
    def width(self):return self.right-self.left
    @property
    def height(self):return self.bottom-self.top
    def contains(self,p,margin=0.0):
        x,y=p;return (self.left+margin-1e-8 <= x <= self.right-margin+1e-8 and
                     self.top+margin-1e-8 <= y <= self.bottom-margin+1e-8)
    @property
    def center(self):return ((self.left+self.right)/2,(self.top+self.bottom)/2)

class Arm:
    def __init__(self,microsteps=8):
        assert microsteps in (1,8)
        self.microsteps=microsteps
        self.output_deg_step=360.0/(MOTOR_FULL_STEPS*microsteps*GEAR_RATIO)
        self.zero=(0,0)
        self.inner_box=None

    def angles(self,step):
        # Steps refer directly to motor shafts; positive = clockwise physical.
        return (HOME_MAIN_DEG+int(step[0])*self.output_deg_step,
                HOME_FOREARM_DEG+int(step[1])*self.output_deg_step)

    @staticmethod
    def from_deg(deg):return math.radians(90.0+deg)

    def shape(self,step):
        main,fore=self.angles(step)
        a,b=self.from_deg(main),self.from_deg(fore)
        O=(BOARD_W/2,0.)
        J=(O[0]+LINK1*math.cos(a), O[1]+LINK1*math.sin(a))
        T=(J[0]+FORWARD*math.cos(b)-SIDE*math.sin(b),
           J[1]+FORWARD*math.sin(b)+SIDE*math.cos(b))
        # A is the input crank pin, B the forearm crank pin, exactly parallel.
        A=(O[0]+BRACKET_WIDTH*math.cos(b), O[1]+BRACKET_WIDTH*math.sin(b))
        B=(J[0]+BRACKET_WIDTH*math.cos(b), J[1]+BRACKET_WIDTH*math.sin(b))
        E=(J[0]+NOMINAL_FOREARM*math.cos(b),J[1]+NOMINAL_FOREARM*math.sin(b))
        return {'O':O,'A':A,'B':B,'J':J,'E':E,'T':T}

    @lru_cache(maxsize=100000)
    def tip(self,s1,s2):return self.shape((s1,s2))['T']

    def ik(self,x,y):
        dx=x-BOARD_W/2;dy=y
        d2=dx*dx+dy*dy
        cosine=(d2-LINK1**2-EFF_RADIUS**2)/(2*LINK1*EFF_RADIUS)
        if abs(cosine)>1+1e-8:
            raise ValueError('Target is beyond arm reach')
        theta_eff=math.acos(max(-1,min(1,cosine)))
        a=math.atan2(dy,dx)-math.atan2(EFF_RADIUS*math.sin(theta_eff),
                                       LINK1+EFF_RADIUS*math.cos(theta_eff))
        b=a+theta_eff-PHASE
        main=math.degrees(a)-90
        fore=math.degrees(b)-90
        return (round((main-HOME_MAIN_DEG)/self.output_deg_step),
                round((fore-HOME_FOREARM_DEG)/self.output_deg_step))

    def permitted(self,step,drawing=False,check_box=True):
        main,fore=self.angles(step)
        rel=fore-main
        extra=DRAWING_CLEARANCE_DEG if drawing else 0.0
        if not (COLLISION_DEG+extra-1e-6 <= rel <= MAX_SEPARATION_DEG-extra+1e-6):
            return False
        # Main axle restricted to a conservative angular range in software.
        # This is not a measured mechanical limit switch.
        if not (-110.0 <= main <= 110.0):return False
        if drawing:
            pos=self.tip(*step)
            if not (BOARD_MARGIN<=pos[0]<=BOARD_W-BOARD_MARGIN and
                    BOARD_MARGIN<=pos[1]<=BOARD_H-BOARD_MARGIN):return False
            if check_box and self.inner_box and not self.inner_box.contains(pos):return False
        return True

    def valid_tip(self,x,y,drawing=True):
        try:
            step=self.ik(x,y)
            return self.permitted(step,drawing=drawing,check_box=False)
        except ValueError:return False

    @staticmethod
    def line_steps(start,end):
        """Exactly the positions at the Pi synchronized integer DDA ticks."""
        dx=end[0]-start[0];dy=end[1]-start[1]
        n=max(abs(dx),abs(dy))
        if n==0:return
        for j in range(1,n+1):
            yield (start[0]+(1 if dx>=0 else -1)*((j*abs(dx))//n),
                   start[1]+(1 if dy>=0 else -1)*((j*abs(dy))//n))

    def edge_ok(self,start,end,drawing):
        if max(abs(end[0]-start[0]),abs(end[1]-start[1]))>20000:return False
        return all(self.permitted(s,drawing) for s in self.line_steps(start,end))

    def inner_workspace(self,step=.35):
        """Largest conservative axis-aligned rectangle capped at half each
        dimension of physical reachable marker-tip bounds. Uses valid-tip grid.
        """
        nx=int(BOARD_W/step); ny=int(BOARD_H/step)
        xs=[(i+.5)*BOARD_W/nx for i in range(nx)]
        ys=[(i+.5)*BOARD_H/ny for i in range(ny)]
        valid=[[self.valid_tip(x,y,True) for x in xs] for y in ys]
        points=[(i,j) for j in range(ny) for i in range(nx) if valid[j][i]]
        if not points:raise ValueError('No reachable board positions')
        # Reachable bounding box is visualization only; must still use IK mask.
        bbox=Box(min(xs[i] for i,j in points),min(ys[j] for i,j in points),
                 max(xs[i] for i,j in points),max(ys[j] for i,j in points))
        capw=bbox.width*INNER_WORKSPACE_FRACTION
        caph=bbox.height*INNER_WORKSPACE_FRACTION
        # Prefix sums over INVALID grid cells for fast entire-rectangle checks.
        pref=[[0]*(nx+1) for _ in range(ny+1)]
        for j in range(ny):
            for i in range(nx):
                pref[j+1][i+1]=pref[j][i+1]+pref[j+1][i]-pref[j][i]+int(not valid[j][i])
        def clear(box):
            i0=max(0,int(box.left/BOARD_W*nx)-1)
            i1=min(nx,int(math.ceil(box.right/BOARD_W*nx))+1)
            j0=max(0,int(box.top/BOARD_H*ny)-1)
            j1=min(ny,int(math.ceil(box.bottom/BOARD_H*ny))+1)
            if i0>=i1 or j0>=j1:return False
            return pref[j1][i1]-pref[j0][i1]-pref[j1][i0]+pref[j0][i0]==0
        best=None
        for j in range(1,ny-1,2):
            for i in range(1,nx-1,2):
                if not valid[j][i]:continue
                cx,cy=xs[i],ys[j]
                hi=min(1.,2*(cx-step)/capw,2*(BOARD_W-cx-step)/capw,
                       2*(cy-step)/caph,2*(BOARD_H-cy-step)/caph)
                if hi<=0:continue
                lo=0.
                for _ in range(10):
                    mid=(lo+hi)*.5
                    box=Box(cx-mid*capw/2,cy-mid*caph/2,
                            cx+mid*capw/2,cy+mid*caph/2)
                    if clear(box):lo=mid
                    else:hi=mid
                area=lo*lo*capw*caph
                if area>0 and (best is None or area>best[0]):
                    best=(area,Box(cx-lo*capw/2+step*.4,
                                   cy-lo*caph/2+step*.4,
                                   cx+lo*capw/2-step*.4,
                                   cy+lo*caph/2-step*.4))
        if best is None or best[1].width<.6 or best[1].height<.6:
            raise ValueError('Cannot fit safe 50% drawing region')
        self.inner_box=best[1]
        return bbox,self.inner_box

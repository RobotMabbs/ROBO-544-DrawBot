"""Image -> integer motor lattice -> cubic B-spline -> integer motor lattice.

No imaginary Cartesian motor target is ever sent to the Pi. The B-spline is
an IDEAL SMOOTH GUIDANCE curve; it is snapped back to valid paired motor steps
for execution. Full stepping will necessarily remain polygonal.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from arm import Arm

@dataclass
class Planned:
    moves:list
    display_paths:list
    desired_paths:list
    mean_error:float
    max_error:float
    reversals:int
    safe_box:object
    reachable_box:object


def resample(path, spacing):
    if not path:return []
    out=[tuple(path[0])]
    for p in path[1:]:
        a=out[-1]
        d=math.dist(a,p)
        n=max(1,math.ceil(d/spacing))
        out += [(a[0]+(p[0]-a[0])*k/n, a[1]+(p[1]-a[1])*k/n)
                for k in range(1,n+1)]
    return out


def bspline(control,spacing=.10):
    """Real UNIFORM CUBIC B-spline basis through integer-lattice CONTROL DOTS.
    Clamps the initial/final point explicitly. These floating spline samples
    are re-snapped to the motor lattice before they can become motor commands.
    """
    if len(control)<3:return resample(control,spacing)
    smooth=[tuple(control[0])]
    pts=[control[0]]+list(control)+[control[-1]]
    for i in range(len(control)-1):
        p0,p1,p2,p3=pts[i:i+4]
        count=max(2,math.ceil(math.dist(p1,p2)/spacing))
        for k in range(1,count+1):
            t=k/count;u=1-t
            weights=(u**3,3*t**3-6*t*t+4,-3*t**3+3*t*t+3*t+1,t**3)
            point=(
                sum(weights[j]*p[0] for j,p in enumerate((p0,p1,p2,p3)))/6,
                sum(weights[j]*p[1] for j,p in enumerate((p0,p1,p2,p3)))/6)
            smooth.append(point)
    smooth[-1]=tuple(control[-1])
    return smooth


class LatticePlanner:
    def __init__(self,arm):
        self.arm=arm
        self.cache={}
        self.sample_pitch=max(.015,arm.output_deg_step*math.pi/180*9)

    def p(self,s):
        s=tuple(map(int,s))
        if s not in self.cache:self.cache[s]=self.arm.tip(*s)
        return self.cache[s]

    def candidates(self,pt,radius=None):
        base=self.arm.ik(*pt)
        r=2 if self.arm.microsteps==1 else 1
        if radius is not None:r=radius
        options=[]
        for i in range(base[0]-r,base[0]+r+1):
            for j in range(base[1]-r,base[1]+r+1):
                s=(i,j)
                if not self.arm.permitted(s,drawing=True):continue
                err=math.dist(self.p(s),pt)
                options.append((s,err))
        if not options:raise ValueError(f'No safe motor grid point near {pt}')
        options.sort(key=lambda a:a[1])
        return options[:12]

    @staticmethod
    def _sign(n):return (n>0)-(n<0)

    def select(self,points,fast=False):
        """Beam DP: error + motor travel + motor reversals across entire stroke."""
        if not points:return []
        beam=None; layers=[]
        for idx,p in enumerate(points):
            cand=self.candidates(p,1 if fast else None)
            rows=[]
            for step,err in cand:
                distance_cost=(err/self.sample_pitch)**2
                if beam is None:
                    rows.append((distance_cost,step,(0,0),-1))
                else:
                    for prev_idx,(prior,old,signs,_) in enumerate(beam):
                        diff=(step[0]-old[0],step[1]-old[1])
                        new_sign=tuple(self._sign(diff[i]) or signs[i] for i in (0,1))
                        rev=sum(bool(diff[i] and signs[i] and self._sign(diff[i])!=signs[i])
                                for i in (0,1))
                        travel=max(map(abs,diff))
                        cost=prior+distance_cost+.017*travel+1.5*rev
                        rows.append((cost,step,new_sign,prev_idx))
            rows.sort(key=lambda row:row[0]);unique=set();next_beam=[]
            for row in rows:
                key=(row[1],row[2])
                if key in unique:continue
                unique.add(key);next_beam.append(row)
                if len(next_beam)>=9:break
            if not next_beam:raise ValueError('No feasible motor-step path')
            layers.append(next_beam);beam=next_beam
        index=min(range(len(beam)),key=lambda k:beam[k][0]);result=[]
        for layer in reversed(layers):
            item=layer[index];result.append(item[1]);index=item[3]
        result.reverse();return result

    @staticmethod
    def unique(seq):
        out=[]
        for p in seq:
            if not out or p!=out[-1]:out.append(p)
        return out

    def stroke(self,desired):
        controls=self.unique(self.select(desired))
        if len(controls)<2:return []
        # A cubic B-spline of the selected physical dot positions.
        smooth=bspline([self.p(s) for s in controls],.10 if self.arm.microsteps==1 else .075)
        # The B-spline is not exactly reachable; snap ALL samples again.
        nodes=self.unique(self.select(smooth,fast=True))
        if len(nodes)<2:return []
        # Ensure the *executed* DDA edges do not cut through forbidden cells.
        for a,b in zip(nodes,nodes[1:]):
            if not self.arm.edge_ok(a,b,drawing=True):
                raise ValueError('The rounded spline would cross the safe drawing boundary')
        return nodes

    def travel(self,start,end):
        """Conservative pen-UP route in integer motor space. Every step checked.
        If straight travel crosses the hard stop, prefer moving the forearm
        farther away from the main rod BEFORE moving the primary axis.
        """
        if start==end:return []
        choices=[(end,),((start[0],end[1]),end),((end[0],start[1]),end)]
        # Intermediate safe gap ≥ 8 deg; attempt both integer axis orders.
        gap=math.ceil((8.0+34.57512606)/self.arm.output_deg_step)
        top=max(start[1],end[1],start[0]+gap,end[0]+gap)
        choices += [((start[0],top),(end[0],top),end)]
        candidates=[]
        for path in choices:
            prev=start;okay=True;cost=0
            for s in path:
                if not self.arm.permitted(s,False) or not self.arm.edge_ok(prev,s,False):
                    okay=False;break
                cost += max(abs(s[0]-prev[0]),abs(s[1]-prev[1]))
                prev=s
            if okay:candidates.append((cost,path))
        if not candidates:
            raise ValueError('No collision-safe pen-up route; no motor commands generated')
        return list(min(candidates,key=lambda row:row[0])[1])


def fit_artwork(strokes,box,pad=.55):
    all_points=[p for path in strokes for p in path]
    if not all_points:raise ValueError('No artwork traced')
    xmin=min(p[0] for p in all_points);xmax=max(p[0] for p in all_points)
    ymin=min(p[1] for p in all_points);ymax=max(p[1] for p in all_points)
    w=max(1,xmax-xmin);h=max(1,ymax-ymin)
    available_w=box.width-2*pad;available_h=box.height-2*pad
    if available_w<.2 or available_h<.2:raise ValueError('Drawing zone too small')
    scale=min(available_w/w,available_h/h)
    cx,cy=box.center
    return [[(cx+(p[0]-(xmin+xmax)/2)*scale,
              cy+(p[1]-(ymin+ymax)/2)*scale) for p in path]
            for path in strokes if len(path)>=2]


def plan(arm,pixel_strokes,limit_points=6500):
    full,box=arm.inner_workspace()
    paths=fit_artwork(pixel_strokes,box)
    pl=LatticePlanner(arm)
    moves=[];drawn=[];last=(0,0);error=[];directions=[0,0];reversals=0
    for path in paths:
        desired=resample(path,.20 if arm.microsteps==1 else .13)
        if len(desired)<2:continue
        nodes=pl.stroke(desired)
        if len(nodes)<2:continue
        # If tracing is too fine for full-step resolution, skip that tiny stroke.
        for s in pl.travel(last,nodes[0]):
            moves.append([*s,False,*pl.p(s)]);last=s
        if last!=nodes[0]:raise AssertionError('Travel route did not reach drawing start')
        # Transition to PEN DOWN is encoded on movement TO next step; servo
        # will be lowered before Pi starts the next wave.
        for s in nodes[1:]:
            diff=(s[0]-last[0],s[1]-last[1])
            for i in (0,1):
                direction=(diff[i]>0)-(diff[i]<0)
                if direction and directions[i] and direction != directions[i]:reversals+=1
                if direction:directions[i]=direction
            moves.append([*s,True,*pl.p(s)]);last=s
        drawn.append([pl.p(s) for s in nodes])
        for p in desired:
            near=min((math.dist(p,pl.p(s)) for s in nodes),default=0.)
            error.append(near)
        if len(moves)>limit_points:
            raise ValueError('Drawing exceeds safe job size; choose a simpler image')
    if not drawn:
        raise ValueError('No drawable strokes at this resolution. Switch to 1/8 stepping or enlarge artwork.')
    for s in pl.travel(last,(0,0)):
        moves.append([*s,False,*pl.p(s)]);last=s
    if last!=(0,0):raise AssertionError('Job must end at manually established home')
    # Final invariant: every actual intermediate step (not only waypoint) is legal.
    previous=(0,0)
    for row in moves:
        target=(int(row[0]),int(row[1]))
        if not arm.edge_ok(previous,target,bool(row[2])):
            raise ValueError('Motor path crosses a workspace/collision limit')
        previous=target
    return Planned(moves,drawn,paths,sum(error)/len(error) if error else 0.,
                   max(error) if error else 0.,reversals,box,full)

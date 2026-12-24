"""ROS-independent static occupancy model. Conservative precheck; Nav2 is the actual planner."""
from collections import deque
import math

class StaticGrid:
    def __init__(self, width, height, resolution, origin, data, clearance=0.20, occupied_threshold=50):
        self.width,self.height=int(width),int(height)
        self.resolution=float(resolution)
        self.origin=tuple(origin)
        self.data=tuple(data)
        self.clearance=float(clearance)
        self.threshold=occupied_threshold
        if (self.width<=0 or self.height<=0 or len(self.data)!=self.width*self.height
                or not math.isfinite(self.resolution) or self.resolution<=0
                or not math.isfinite(self.clearance) or self.clearance<0
                or len(self.origin)!=3 or not all(math.isfinite(v) for v in self.origin)):
            raise ValueError("invalid occupancy grid")
        self._free_cache={}
        self._start=None; self._distance={};self._parent={}
        r=math.ceil(self.clearance/self.resolution)
        # Cell center to nearest edge of neighbouring occupied cell, conservative margin.
        self._offsets=[(dx,dy) for dx in range(-r-1,r+2) for dy in range(-r-1,r+2)
            if math.hypot(max(0,abs(dx)-0.5), max(0,abs(dy)-0.5))*self.resolution <= self.clearance+1e-9]

    def grid_xy(self,point):
        x,y=point[:2];ox,oy,a=self.origin
        if not all(math.isfinite(v) for v in (x,y)):return (-1.,-1.)
        dx,dy=x-ox,y-oy
        return ((math.cos(a)*dx+math.sin(a)*dy)/self.resolution,(-math.sin(a)*dx+math.cos(a)*dy)/self.resolution)
    def cell(self,point):
        return tuple(math.floor(v) for v in self.grid_xy(point))

    def center(self,cell):
        x,y=((c+0.5)*self.resolution for c in cell); ox,oy,a=self.origin
        return ox+math.cos(a)*x-math.sin(a)*y,oy+math.sin(a)*x+math.cos(a)*y

    def raw_free(self,c):
        x,y=c
        if not(0<=x<self.width and 0<=y<self.height):return False
        v=self.data[y*self.width+x]
        return 0<=v<self.threshold

    def safe_cell(self,c):
        if c not in self._free_cache:
            self._free_cache[c]=all(self.raw_free((c[0]+dx,c[1]+dy)) for dx,dy in self._offsets)
        return self._free_cache[c]

    def safe(self,point):return self.safe_cell(self.cell(point))
    def line_free(self,a,b,clearance=False):
        """Supercover cell traversal: corner crossings include both adjacent cells."""
        if not all(math.isfinite(v) for v in (*a[:2],*b[:2])):return False
        ax,ay=self.grid_xy(a);bx,by=self.grid_xy(b)
        x,y=math.floor(ax),math.floor(ay);end=(math.floor(bx),math.floor(by))
        dx,dy=bx-ax,by-ay
        sx=(dx>0)-(dx<0);sy=(dy>0)-(dy<0)
        tx=((x+(1 if sx>0 else 0))-ax)/dx if sx else math.inf
        ty=((y+(1 if sy>0 else 0))-ay)/dy if sy else math.inf
        stepx=abs(1/dx) if sx else math.inf;stepy=abs(1/dy) if sy else math.inf
        checker=self.safe_cell if clearance else self.raw_free
        while True:
            if not checker((x,y)):return False
            if (x,y)==end:return True
            # Exact corner touch: conservatively include adjacent cells.
            if math.isclose(tx,ty,abs_tol=1e-10,rel_tol=0.) and math.isfinite(tx):
                if not checker((x+sx,y)) or not checker((x,y+sy)):return False
                x+=sx;y+=sy;tx+=stepx;ty+=stepy
            elif tx<ty:x+=sx;tx+=stepx
            else:y+=sy;ty+=stepy
            if not (0<=x<self.width and 0<=y<self.height):return False

    def _paths(self,robot):
        start=self.cell(robot)
        if start==self._start:return
        self._start=start; self._distance={};self._parent={}
        if not self.safe_cell(start):return
        self._distance[start]=0
        queue=deque([start])
        while queue:
            cell=queue.popleft()
            x,y=cell
            for nxt in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if nxt not in self._distance and self.safe_cell(nxt):
                    self._distance[nxt]=self._distance[cell]+1
                    self._parent[nxt]=cell;queue.append(nxt)

    def path_distance(self,robot,point):
        self._paths(robot)
        return self._distance.get(self.cell(point),math.inf)*self.resolution

    def route(self,start,end):
        """Four-connected path + safe line simplification, used by fake only."""
        self._paths(start);c=self.cell(end)
        if c not in self._distance:return []
        cells=[c]
        while cells[-1]!=self._start:cells.append(self._parent[cells[-1]])
        points=[tuple(start[:2])]+[self.center(c) for c in reversed(cells[1:-1])]+[tuple(end[:2])]
        if len(points)<2:return points
        out=[];i=0
        while i<len(points)-1:
            j=len(points)-1
            while j>i+1 and not self.line_free(points[i],points[j],True):j-=1
            if not self.line_free(points[i],points[j],True):return []
            out.append(points[j]);i=j
        return out


"""Incremental RRTX-style local road-map planner, independent of Qt/ESP32.

A persistent sampled graph is rooted at the committed global-route rejoin.
Each vertex maintains g and lmc (one-step lookahead); an inconsistency queue
propagates both increases and decreases after edge validity changes. The graph
and unaffected costs survive successive LiDAR scans. A bounded local window
is rebuilt only when the committed rejoin leaves the planning window.

Unlike ordinary RRT, this maintains and rewires a persistent graph in response
to edge insertions/deletions. It is a finite sampled approximation of RRTX,
not an asymptotic-optimality guarantee for arbitrary unknown environments.
"""
from __future__ import annotations
import heapq
import random
import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
from config import ROBOT_COLLISION_CLEARANCE_M, MAP_FREE

INF = float('inf')


def length(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def closest_on_path(point, path):
    """Return distance traveled along a polyline and closest map point."""
    best = (INF, 0.0, path[0])
    travelled = 0.0
    for a, b in zip(path, path[1:]):
        d = length(a, b)
        if d < 1.e-9:
            continue
        t = min(1.0, max(0., ((point[0]-a[0])*(b[0]-a[0]) +
                                  (point[1]-a[1])*(b[1]-a[1]))/d**2))
        p = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
        candidate = (length(point,p), travelled+t*d, p)
        if candidate[0] < best[0]:
            best = candidate
        travelled += d
    return best[1], best[2]


def point_at_distance(path, distance):
    if not path:
        return None
    for a, b in zip(path,path[1:]):
        d = length(a,b)
        if d >= distance and d > 1.e-9:
            t=distance/d
            return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
        distance-=d
    return tuple(path[-1])


def path_suffix(path, point):
    """Retain the original path after a validated rejoin, without a jump."""
    i_best, t_best, best_d = 0, 0., INF
    for i,(a,b) in enumerate(zip(path,path[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]
        d2=dx*dx+dy*dy
        t=min(1.,max(0.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/d2)) if d2>0 else 0
        distance=length(point,(a[0]+t*dx,a[1]+t*dy))
        if distance<best_d:
            i_best,t_best,best_d=i,t,distance
    return [tuple(point)] + [tuple(x) for x in path[i_best+1:]]


class CostField:
    """Metric center-to-obstacle clearance, inflated exactly once.

    UNKNOWN is blocked in the saved map. Live LiDAR endpoints occupy a
    separate layer. Raster distance values include conservative cell error.
    """
    def __init__(self, grid):
        self.grid=grid
        self.res=float(grid.resolution)
        self.origin=(float(grid.origin_x),float(grid.origin_y))
        self.shape=(grid.height_cells,grid.width_cells)
        free = np.asarray(grid._cells,dtype=np.int16).reshape(self.shape)==MAP_FREE
        self.static_clearance=distance_transform_edt(free)*self.res
        self.dynamic_clearance=np.full(self.shape,INF,dtype=np.float32)
        self._key=None
        self.observation_count=0
        self.padding=ROBOT_COLLISION_CLEARANCE_M + self.res/math.sqrt(2)

    def world_index(self,p):
        x=int(math.floor((p[0]-self.origin[0])/self.res))
        y=int(math.floor((p[1]-self.origin[1])/self.res))
        if x<0 or y<0 or x>=self.shape[1] or y>=self.shape[0]:
            return None
        return y,x

    def update_dynamic(self, points, predicted=()):
        indices=set()
        for p in list(points)+list(predicted):
            if len(p)<2 or not all(math.isfinite(float(v)) for v in p[:2]):
                continue
            ix=self.world_index(p)
            if ix is not None:
                indices.add(ix)
        key=frozenset(indices)
        if key==self._key:
            return False
        self._key=key
        if not indices:
            self.dynamic_clearance.fill(INF)
        else:
            free=np.ones(self.shape,dtype=np.uint8)
            for y,x in indices:
                free[y,x]=0
            self.dynamic_clearance=distance_transform_edt(free)*self.res
        self.observation_count+=1
        return True

    def clearance(self,p):
        ix=self.world_index(p)
        if ix is None:
            return -INF
        y,x=ix
        return min(float(self.static_clearance[y,x]),
                   float(self.dynamic_clearance[y,x]))-self.res/math.sqrt(2)

    def safe(self,p):
        return self.clearance(p) > ROBOT_COLLISION_CLEARANCE_M

    def edge_safe(self,a,b):
        d=length(a,b)
        n=max(1,math.ceil(d/(self.res*0.75)))
        for i in range(n+1):
            t=i/n
            if not self.safe((a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t)):
                return False
        return True

    def polyline_safe(self,path):
        return bool(path) and (self.safe(path[0]) if len(path)==1 else
            all(self.edge_safe(a,b) for a,b in zip(path,path[1:])))


@dataclass
class Vertex:
    pos: tuple
    g: float=INF
    lmc: float=INF
    parent: int|None=None


class IncrementalRRTX:
    """Goal-rooted persistent random-geometric graph with RRTX rewiring.

    Geometry is sampled in a bounded strip around the requested local route;
    the graph survives obstacle changes. Parent pointers always point to a
    lower-cost neighbor. Edge costs are refreshed and inconsistent costs
    propagated instead of rerunning an independent start-to-goal search.
    """
    def __init__(self, grid):
        self.field=CostField(grid)
        self.nodes=[]
        self.edges={}
        self.neighbours=[]
        self.root=None
        self.anchor=None
        self.queued=[]
        self.versions=[]
        self.changed_edges=0
        self.graph_builds=0
        self.repairs=0
        self.reused_vertices=0
        self.last_result=None
        self._rng=random.Random(9173)

    def _enqueue(self,i):
        self.versions[i]+=1
        if self.nodes[i].g!=self.nodes[i].lmc:
            v=self.nodes[i]
            heapq.heappush(self.queued,(min(v.g,v.lmc),self.versions[i],i))

    def _update_vertex(self,i):
        v=self.nodes[i]
        if i==self.root:
            v.lmc=0.0
            v.parent=None
        else:
            best=(INF,None)
            for j in self.neighbours[i]:
                cost=self.edges[(min(i,j),max(i,j))][1]
                total=cost+self.nodes[j].g
                if total<best[0]:
                    best=(total,j)
            v.lmc,v.parent=best
        self._enqueue(i)

    def _reduce_inconsistency(self,max_steps=30000):
        steps=0
        while self.queued and steps<max_steps:
            _,version,i=heapq.heappop(self.queued)
            if version!=self.versions[i]:
                continue
            v=self.nodes[i]
            if v.g==v.lmc:
                continue
            if v.g>v.lmc:
                v.g=v.lmc
                affected=self.neighbours[i]
            else:
                v.g=INF
                self._update_vertex(i)
                affected=self.neighbours[i]
            for j in affected:
                self._update_vertex(j)
            steps+=1
        return not self.queued

    def _weighted_edge_length(self,a,b):
        """Favor the shortest detour that stays close to the global corridor.

        This is a SOFT preference, not an obstacle rule: a larger detour is
        still allowed if the near-route lanes are blocked.
        """
        geometric=length(a,b)
        if self.anchor is None:
            return geometric
        start,end=self.anchor
        axis=length(start,end)
        if axis<1.e-6:
            return geometric
        mx,my=(a[0]+b[0])*.5,(a[1]+b[1])*.5
        lateral=abs((end[0]-start[0])*(my-start[1])-
                    (end[1]-start[1])*(mx-start[0]))/axis
        return geometric*(1.+.7*min(1.,lateral/.65))

    def _add(self,p):
        self.nodes.append(Vertex(tuple(map(float,p))))
        self.neighbours.append(set())
        self.versions.append(0)
        return len(self.nodes)-1

    def _build(self,start,rejoin):
        self.nodes=[];self.edges={};self.neighbours=[];self.versions=[];self.queued=[]
        self.anchor=(tuple(start),tuple(rejoin))
        ax,ay=start; bx,by=rejoin
        dx,dy=bx-ax,by-ay
        d=max(.01,math.hypot(dx,dy))
        nx,ny=-dy/d,dx/d
        ux,uy=dx/d,dy/d
        # Persistent sampled states. Extra lateral lanes make local detours
        # possible while preferring shorter near-route paths.
        longitudinal=np.arange(-.12,d+.18,.115)
        lateral=np.arange(-.56,.57,.085)
        positions=[]
        for s in longitudinal:
            for l in lateral:
                p=(ax+ux*s+nx*l,ay+uy*s+ny*l)
                if self.field.safe(p):
                    positions.append(p)
        # Goal is deliberately fixed during subsequent incremental repairs.
        positions.append(tuple(rejoin))
        for p in positions:
            self._add(p)
        self.root=len(self.nodes)-1
        if len(self.nodes)>1:
            coords=np.asarray([v.pos for v in self.nodes],dtype=float)
            tree=cKDTree(coords)
            for i,p in enumerate(coords):
                for j in tree.query_ball_point(p,r=.27):
                    if j<=i or length(coords[i],coords[j]) < 1.e-6:
                        continue
                    if self.field.edge_safe(self.nodes[i].pos,self.nodes[j].pos):
                        edge_weight=self._weighted_edge_length(self.nodes[i].pos,self.nodes[j].pos)
                        self.edges[(i,j)]=[edge_weight,edge_weight]
                    else:
                        edge_weight=self._weighted_edge_length(self.nodes[i].pos,self.nodes[j].pos)
                        self.edges[(i,j)]=[edge_weight,INF]
                    self.neighbours[i].add(j);self.neighbours[j].add(i)
        self.anchor=(tuple(start),tuple(rejoin))
        self.nodes[self.root].lmc=0.
        self._enqueue(self.root)
        self._reduce_inconsistency()
        self.graph_builds+=1
        self._expand_samples(35)

    def _expand_samples(self,count=30):
        """RRTX graph sampling/rewiring without replacing existing vertices."""
        if self.anchor is None or len(self.nodes)>=550:
            return 0
        a,b=self.anchor
        d=max(.01,length(a,b))
        ux,uy=(b[0]-a[0])/d,(b[1]-a[1])/d
        nx,ny=-uy,ux
        new=[]
        for _ in range(count*3):
            if len(new)>=count or len(self.nodes)+len(new)>=550:
                break
            along=self._rng.uniform(-.18,d+.18)
            offset=self._rng.uniform(-.86,.86)
            p=(a[0]+along*ux+offset*nx,a[1]+along*uy+offset*ny)
            if self.field.safe(p):
                new.append(p)
        if not new:
            return 0
        old_count=len(self.nodes)
        for p in new:self._add(p)
        tree=cKDTree([v.pos for v in self.nodes])
        for i in range(old_count,len(self.nodes)):
            near=tree.query_ball_point(self.nodes[i].pos,r=.28)
            for j in near:
                if i==j:continue
                key=(min(i,j),max(i,j))
                if key in self.edges:continue
                d=length(self.nodes[i].pos,self.nodes[j].pos)
                valid=self.field.edge_safe(self.nodes[i].pos,self.nodes[j].pos)
                weight=self._weighted_edge_length(self.nodes[i].pos,self.nodes[j].pos)
                self.edges[key]=[weight,weight if valid else INF]
                self.neighbours[i].add(j);self.neighbours[j].add(i)
            self._update_vertex(i)
        self._reduce_inconsistency()
        return len(new)

    def update_obstacles(self,points,predicted=()):
        if not self.field.update_dynamic(points,predicted):
            return 0
        changed=set()
        for (i,j),edge in self.edges.items():
            # Static legality is included; only existing graph adjacency
            # is reconsidered. Unaffected edges/vertices remain in memory.
            cost=edge[0] if self.field.edge_safe(self.nodes[i].pos,self.nodes[j].pos) else INF
            if cost!=edge[1]:
                edge[1]=cost
                changed.update((i,j))
                self.changed_edges+=1
        for i in changed:
            self._update_vertex(i)
        if changed:
            self.repairs+=1
            self._reduce_inconsistency()
        self.reused_vertices=len(self.nodes)
        return len(changed)

    def _connect_start(self,start):
        # Temporary query edges do NOT reset the persistent RRTX graph.
        if not self.field.safe(start):
            return None
        candidates=[]
        for i,v in enumerate(self.nodes):
            d=length(start,v.pos)
            if d < .43 and math.isfinite(v.g):
                candidates.append((d+v.g,i))
        candidates.sort()
        for _,i in candidates[:30]:
            if self.field.edge_safe(start,self.nodes[i].pos):
                return i
        return None

    def plan(self,start,rejoin,obstacles=(),predicted=()):
        start=tuple(start);rejoin=tuple(rejoin)
        if not all(math.isfinite(z) for z in (*start,*rejoin)):
            return None
        # Retain and repair the same goal-rooted graph as long as it covers
        # the moving start. Change of rejoin only requires a new local window.
        if (self.anchor is None or length(rejoin,self.anchor[1])>.045 or
            length(start,self.anchor[0])>.72):
            self.field.update_dynamic(obstacles,predicted)
            self._build(start,rejoin)
        else:
            self.update_obstacles(obstacles,predicted)
        entry=self._connect_start(start)
        if entry is None:
            # Bounded anytime samples are added around the current committed
            # corridor. The old vertices and all their valid costs remain.
            self._expand_samples(35)
            entry=self._connect_start(start)
        if entry is None:
            return None
        path=[start]
        seen=set()
        i=entry
        while i is not None and i not in seen and len(seen)<len(self.nodes):
            seen.add(i)
            path.append(self.nodes[i].pos)
            if i==self.root:
                break
            i=self.nodes[i].parent
        if i!=self.root:
            return None
        path.append(rejoin)
        path=[p for k,p in enumerate(path) if k==0 or length(p,path[k-1])>1.e-5]
        if not self.field.polyline_safe(path):
            return None
        self.last_result=path
        return path


def smooth_detour(raw, field):
    """Collision-aware shortcuts and rounded Bezier corners, fail closed."""
    if not raw or not field.polyline_safe(raw):
        return None
    reduced=[raw[0]]
    i=0
    while i<len(raw)-1:
        best=i+1
        for j in range(len(raw)-1,i,-1):
            if field.edge_safe(raw[i],raw[j]):
                best=j;break
        reduced.append(raw[best]);i=best
    if len(reduced)<3:
        return reduced
    # Tighten a safe polyline toward the straight A*-route corridor without
    # ever moving endpoints or cutting through the true robot footprint.
    # This avoids unnecessary bulges from the randomly sampled roadmap.
    for _ in range(5):
        changed=False
        for j in range(1,len(reduced)-1):
            a,b,c=reduced[j-1],reduced[j],reduced[j+1]
            mid=((a[0]+c[0])*.5,(a[1]+c[1])*.5)
            for fraction in (.65,.42,.22,.10):
                candidate=(b[0]+fraction*(mid[0]-b[0]),
                           b[1]+fraction*(mid[1]-b[1]))
                if (field.edge_safe(a,candidate) and
                    field.edge_safe(candidate,c) and
                    length(candidate,mid)<length(b,mid)-.001):
                    reduced[j]=candidate
                    changed=True
                    break
        if not changed:break
    result=[reduced[0]]
    for a,b,c in zip(reduced,reduced[1:],reduced[2:]):
        d1=length(a,b);d2=length(b,c)
        if min(d1,d2)<.045:
            result.append(b);continue
        cut=min(.11,.32*d1,.32*d2)
        t=cut/d1;u=cut/d2
        entry=(b[0]+t*(a[0]-b[0]),b[1]+t*(a[1]-b[1]))
        leave=(b[0]+u*(c[0]-b[0]),b[1]+u*(c[1]-b[1]))
        curve=[]
        for j in range(1,6):
            q=j/5
            curve.append(((1-q)**2*entry[0]+2*q*(1-q)*b[0]+q*q*leave[0],
                          (1-q)**2*entry[1]+2*q*(1-q)*b[1]+q*q*leave[1]))
        option=result+[entry]+curve
        if field.polyline_safe(option[-7:]):
            result=option
        else:
            result.append(b)
    result.append(reduced[-1])
    return result if field.polyline_safe(result) else reduced


def blend_rejoin(detour, suffix, field):
    """Smooth the detour/global-path junction without rewriting the A* route.

    A short quadratic rounding is committed only when the ENTIRE executable
    polyline passes both static and current dynamic collision checks.
    """
    base=list(detour)+list(suffix[1:])
    if len(detour)<2 or len(suffix)<2 or not field.polyline_safe(base):
        return base if field.polyline_safe(base) else None
    a,b,c=detour[-2],detour[-1],suffix[1]
    incoming=length(a,b); outgoing=length(b,c)
    if min(incoming,outgoing)<.045:
        return base
    cut=min(.15,.32*incoming,.32*outgoing)
    entry=(b[0]+(a[0]-b[0])*cut/incoming,
           b[1]+(a[1]-b[1])*cut/incoming)
    leave=(b[0]+(c[0]-b[0])*cut/outgoing,
           b[1]+(c[1]-b[1])*cut/outgoing)
    arc=[entry]
    for i in range(1,9):
        t=i/8
        arc.append(((1-t)**2*entry[0]+2*t*(1-t)*b[0]+t*t*leave[0],
                    (1-t)**2*entry[1]+2*t*(1-t)*b[1]+t*t*leave[1]))
    candidate=list(detour[:-1])+arc+list(suffix[1:])
    return candidate if field.polyline_safe(candidate) else base

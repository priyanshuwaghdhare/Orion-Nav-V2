"""Saved-map localization only. Runs in localization workers, never in motor control."""
import math
import time
import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates, label, convolve
from scipy.optimize import least_squares


def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi


class SavedMapMatcher:
    def __init__(self, grid):
        self.res=grid.resolution
        self.origin=np.array([grid.origin_x,grid.origin_y])
        self.cells=np.asarray(grid._cells).reshape(grid.height_cells,grid.width_cells)
        self.distance=distance_transform_edt(self.cells!=100)*self.res
        self.tested=0
        occupied = self.cells == 100
        components, _ = label(occupied, np.ones((3, 3)))
        sizes = np.bincount(components.ravel())
        radius = max(1, int(math.ceil(.06/self.res)))
        support = convolve(occupied.astype(np.int16), np.ones((2*radius+1, 2*radius+1), np.int16), mode='constant')
        # A one/two-cell isolated fragment has weaker wall evidence, but is not
        # erased. Connected thin walls and nearby wall fragments retain full weight.
        weak = occupied & (sizes[components]*self.res*self.res <= .0008+1e-12) & (support <= 2)
        self.wall_weight = np.where(weak, .5, 1.)
        self._free_positions = None

    @staticmethod
    def points(scan):
        p=np.array([(v['x'],v['y']) if isinstance(v,dict) else (v.x,v.y) for v in scan],float)
        if p.ndim!=2 or p.shape[1]!=2:return np.empty((0,2))
        p=p[np.isfinite(p).all(axis=1)]
        r=np.linalg.norm(p,axis=1);p=p[(r>=.12)&(r<=8.)]
        if len(p)>360:p=p[np.linspace(0,len(p)-1,360,dtype=int)]
        return p

    @staticmethod
    def world(p,pose):
        c,s=np.cos(pose[2]),np.sin(pose[2])
        return p@np.array([[c,s],[-s,c]])+pose[:2]

    def distances(self,world):
        ij=(world-self.origin)/self.res-.5
        clipped=np.clip(ij,[0,0],[self.cells.shape[1]-1,self.cells.shape[0]-1])
        edge=map_coordinates(self.distance,[clipped[...,1],clipped[...,0]],order=1,mode='nearest')
        return edge+np.linalg.norm(ij-clipped,axis=-1)*self.res

    def values(self,world):
        ij=np.floor((world-self.origin)/self.res).astype(int)
        ok=(ij[...,0]>=0)&(ij[...,0]<self.cells.shape[1])&(ij[...,1]>=0)&(ij[...,1]<self.cells.shape[0])
        out=np.full(ok.shape,-1);out[ok]=self.cells[ij[...,1][ok],ij[...,0][ok]]
        return out

    def metrics(self,p,pose):
        world=self.world(p,pose);d=self.distances(world)
        ratio=float(np.mean(d<.10));rmse=float(np.sqrt(np.mean(np.minimum(d,.3)**2)))
        # Check complete beam interiors at 4 cm spacing, excluding the endpoint.
        v=world-pose[:2];length=np.linalg.norm(v,axis=1)
        steps=np.arange(.12,8.,.04)
        interior=steps[None,:] < length[:,None]-.15
        samples=pose[:2]+v[:,None,:]/length[:,None,None]*steps[None,:,None]
        hits = (self.values(samples)==100)&interior
        blocked = hits.any(axis=1)
        ij = np.floor((samples-self.origin)/self.res).astype(int)
        xx = np.clip(ij[...,0], 0, self.cells.shape[1]-1)
        yy = np.clip(ij[...,1], 0, self.cells.shape[0]-1)
        per_beam = np.where(hits, self.wall_weight[yy,xx], 0.).max(axis=1)
        contradiction = float(per_beam.mean())
        raw_contradiction = float(blocked.mean())
        angles = np.arctan2(p[:,1], p[:,0])
        sectors = np.minimum(11, ((angles+np.pi)/(2*np.pi)*12).astype(int))
        matched_sectors = int(len(np.unique(sectors[d<.10])))
        score=float(np.exp(-.5*(d/.08)**2).mean())-.6*contradiction
        valid=(self.values(np.array([pose[:2]]))[0]==0 and ratio>=.70 and rmse<=.15 and contradiction<=.12)
        reasons=[]
        if self.values(np.array([pose[:2]]))[0]!=0: reasons.append('robot origin is not known free')
        if ratio<.70: reasons.append('endpoint match ratio below 0.70')
        if rmse>.15: reasons.append('clipped endpoint RMSE above 0.15 m')
        if contradiction>.12: reasons.append('ray conflict fraction above 0.12')
        return dict(score=score,ratio=ratio,rmse=rmse,contradiction=contradiction,valid=bool(valid),
                    reasons=reasons, raw_contradiction=raw_contradiction,
                    raw_blocked_beams=int(blocked.sum()),
                    weak_only_blocked_beams=int(((per_beam>0)&(per_beam<1)).sum()),
                    matched_angular_sectors=matched_sectors,
                    unknown_endpoint_fraction=float((self.values(world)==-1).mean()),
                    known_unmatched_fraction=float(((d>=.10)&(self.values(world)!=-1)).mean()))

    def refine(self,p,pose,xy=.24,angle=math.radians(8)):
        bounds=np.array([xy,xy,angle]);pose=np.asarray(pose,float)
        fit=least_squares(lambda q:self.distances(self.world(p,q)),pose,
                          bounds=(pose-bounds,pose+bounds),diff_step=1e-3,
                          loss='soft_l1',f_scale=.05,max_nfev=45)
        q=fit.x;q[2]=wrap(q[2]);return q

    def free_positions(self):
        if self._free_positions is not None:
            return self._free_positions
        stride = max(1, round(.16/self.res))
        yy, xx = np.where(self.cells==0)
        columns = int(math.ceil(self.cells.shape[1]/stride))
        keys = (yy//stride)*columns+xx//stride
        centre_distance = (xx%stride-stride/2)**2+(yy%stride-stride/2)**2
        order = np.lexsort((centre_distance, keys))
        _, index = np.unique(keys[order], return_index=True)
        selected = order[index]
        self._free_positions = np.column_stack((xx[selected], yy[selected]))*self.res+self.origin+.5*self.res
        return self._free_positions

    def search(self,p):
        self.tested = 0
        if len(p)<80:return None,dict(reason='insufficient scan points')
        if not np.any(self.cells==100):return None,dict(reason='empty map')
        xy = self.free_positions()
        if not len(xy):return None,dict(reason='no free map cells')
        sample=p[::max(1,len(p)//120)]
        candidates=[]
        started=time.perf_counter()
        for theta in np.arange(-np.pi,np.pi,np.deg2rad(5)):
            rotated=self.world(sample,[0,0,theta])
            for start in range(0,len(xy),256):
                batch=xy[start:start+256]
                d=self.distances(batch[:,None,:]+rotated)
                scores=np.exp(-.5*(d/.20)**2).mean(axis=1)
                self.tested+=len(batch)
                for i in np.argsort(scores)[-10:]:
                    candidates.append((float(scores[i]),np.array([*batch[i],theta])))
            if time.perf_counter()-started>18.:
                return None,dict(reason='global search work budget exceeded; no pose accepted',tested=self.tested)
        seeds=[]
        for score,q in sorted(candidates,key=lambda x:x[0],reverse=True):
            if all(np.linalg.norm(q[:2]-v[:2])>.3 or abs(wrap(q[2]-v[2]))>np.deg2rad(12) for v in seeds):
                seeds.append(q)
            if len(seeds)>=100:break
        refined=[]
        for q in seeds:
            if time.perf_counter()-started>22.:
                return None,dict(reason='candidate refinement work budget exceeded; no pose accepted',tested=self.tested)
            q=self.refine(p,q,xy=.30,angle=math.radians(10))
            q=self.refine(p,q,xy=.12,angle=math.radians(4))
            metrics=self.metrics(p,q)
            refined.append((metrics['score'],q,metrics))
        refined.sort(key=lambda x:x[0],reverse=True)
        best=refined[0]
        competitors=[]
        for r in refined[1:]:
            if np.linalg.norm(r[1][:2]-best[1][:2])<=.35 and abs(wrap(r[1][2]-best[1][2]))<=np.deg2rad(12):
                continue
            if all(np.linalg.norm(r[1][:2]-np.asarray(v['pose'])[:2])>.30 or
                   abs(wrap(r[1][2]-v['pose'][2]))>np.deg2rad(12) for v in competitors):
                competitors.append(dict(pose=r[1].tolist(),score=float(r[0]),valid=r[2]['valid']))
            if len(competitors)>=8:break
        # No observed competitor is insufficient evidence for a perfect margin.
        margin=0. if not competitors else best[0]-competitors[0]['score']
        details=dict(best[2],margin=float(margin),pose=best[1].tolist(),tested=self.tested,
                     refined_candidates=len(refined),free_position_seeds=len(xy),
                     competitors=competitors,
                     competitor_pose=None if not competitors else competitors[0]['pose'],
                     competitor_score=None if not competitors else competitors[0]['score'])
        if margin<.05:
            details['reasons']=details['reasons']+['global ambiguity margin below 0.05 or insufficient alternative coverage']
        if not best[2]['valid'] or margin<.05:
            return None,dict(details,reason='weak or ambiguous global alignment')
        return best[1],details

    def verify(self,p,pose,competitors=()):
        q, details=self.track(p,pose,xy=.08,angle=3.)
        if q is None:return q,details
        rescored=[]
        for competitor in competitors[:8]:
            other=self.refine(p,competitor['pose'],xy=.08,angle=math.radians(3))
            if np.linalg.norm(other[:2]-q[:2])<=.35 and abs(wrap(other[2]-q[2]))<=np.deg2rad(12):
                continue
            info=self.metrics(p,other)
            rescored.append(dict(pose=other.tolist(),score=float(info['score']),valid=info['valid']))
        rescored.sort(key=lambda v:v['score'],reverse=True)
        details=dict(details,competitors=rescored)
        if rescored:
            margin=details['score']-rescored[0]['score']
            details['margin']=float(margin)
            if margin<.05:
                reasons=details['reasons']+['competing pose remains plausible on fresh verification scan']
                return None,dict(details,valid=False,reasons=reasons,reason='ambiguous verification')
        return q,details

    def track(self,p,pose,xy=.25,angle=8.):
        if len(p)<80:return None,dict(reason='insufficient scan points')
        pose=np.asarray(pose,float)
        near=self.refine(p,pose,min(xy,.08),np.deg2rad(min(angle,3.)))
        # Endpoint-only optimization can worsen ray consistency. Validate the
        # actual odometry prediction as well; it is never accepted without the
        # same endpoint, origin and wall-conflict gates as a refined pose.
        candidates=[(near,self.metrics(p,near)),(pose.copy(),self.metrics(p,pose))]
        valid=[v for v in candidates if v[1]['valid']]
        if not valid and (xy>.08 or angle>3.):
            wide=self.refine(p,pose,xy,np.deg2rad(angle))
            info=self.metrics(p,wide);candidates.append((wide,info))
            if info['valid']:valid.append((wide,info))
        pool=valid or candidates
        best=max(pool,key=lambda v:v[1]['score'])
        # Resolve virtually equal scores toward the short-term prediction.
        close=[v for v in pool if v[1]['score']>=best[1]['score']-.005]
        q,m=min(close,key=lambda v:np.linalg.norm(v[0][:2]-pose[:2])+abs(wrap(v[0][2]-pose[2])))
        m=dict(m,pose=q.tolist(),local_candidates=len(candidates),
               reason='accepted' if m['valid'] else '; '.join(m['reasons']))
        return (q if m['valid'] else None),m

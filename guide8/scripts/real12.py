"""Static lab audit. No points are removed from planning or verification."""
import csv
import json
import sys
from pathlib import Path
from scipy.spatial import cKDTree
import numpy as np
from real11 import R,T,half,margin,fit_floor,residual,near,match,read,deskew

def table(path,rows):
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def ground(a,h):
    pos=a['pose'][:,:3]
    origin=np.median(pos,axis=0)
    # Translate the height search band used in Real-11 to the suspended test.
    def local(group):
        x=np.vstack(group)-origin
        x=x[np.linalg.norm(x[:,:2],axis=1)<4.5]
        x[:,2]+=h-.15
        return x
    plane=fit_floor(local(a['reg'][::2]))
    held=local(a['reg'][1::2])
    low=held[(held[:,2]>-.35)&(held[:,2]<-.045)]
    d=abs(residual(low,plane))
    inliers=low[d<=.02]
    if len(inliers)<300 or len(inliers)<.25*len(low) or np.linalg.norm(plane[:2])>.1:
        raise ValueError('未可靠识别地面')
    plane[2]+=origin[2]-h+.15-origin[:2]@plane[:2]
    height=float(np.median(residual(pos,plane)))
    if abs(height-h)>.10:raise ValueError('实测高度与点云不一致')
    # Conservative horizontal bound over a 4 m disk, not a new clearance threshold.
    floor=float(origin[2]-height+4*np.linalg.norm(plane[:2]))
    return dict(plane=plane.tolist(),height_m=height,held_inliers=len(inliers),
                held_fraction=len(inliers)/len(low),floor_bound_m=floor)

def prepare():
    Path('lab.cal').write_text('camera_init body livox_frame 192 '+' '.join(map(str,np.r_[T,R.ravel()]))+'\n')
    for file in sorted(Path('.').glob('*.npz')):
        name=file.stem
        a=read(name)
        if np.max(np.linalg.norm(a['rot']-a['rot'][0],axis=(1,2)))>.06:
            raise ValueError('非静态姿态 '+name)
        val=Path(name+'.height').read_text().strip()
        h=1.0 if val=='unknown' else float(val)/100
        if not .08<h<1.8:raise ValueError('高度单位应为厘米')
        meta=ground(a,h)
        meta['measured_height_cm']=val
        Path(name+'.json').write_text(json.dumps(meta,indent=2))
        Path(name+'.floor').write_text('%.9f\n'%meta['floor_bound_m'])
        p,frames=near(a)
        table(Path(name+'-near.csv'),[dict(frame=int(i),x=x,y=y,z=z) for i,(x,y,z) in zip(frames,p)]) if len(p) else None
        np.savez(Path('refs')/(name+'.npz'),p=p,frames=frames)
        print(name,meta,flush=True)
        del a

def summarize():
    results=[]
    for file in sorted(Path('.').glob('*.npz')):
        name=file.stem
        a=read(name)
        p,frames=near(a)
        other='shift' if name=='clear' else 'clear'
        with np.load('refs/'+other+'.npz') as ref:
            matches=match(p,ref['p'],ref['frames'])
        meta=json.loads(Path(name+'.json').read_text())
        plane=np.array(meta['plane'])
        folder,=Path(name).glob('real10.*/comparison.csv')
        aligned=deskew(a)
        for r in csv.DictReader(folder.open()):
            i=int(r['frame'])
            assert int(r['stamp_ns'])==a['stamps'][i]
            trial=folder.parent/(str(i)+'-'+r['arm'])
            pos=a['pose'][i,:3]
            rot=a['rot'][i]
            heading=rot[:2,0]/np.linalg.norm(rot[:2,0])
            forward=np.r_[heading,0.]
            left=np.cross([0.,0.,1.],forward)
            lo=np.searchsorted(a['ticks'],a['stamps'][i]-199000000)
            pts=aligned[lo:a['ends'][i]]
            assert len(pts) and np.isfinite(pts).all()
            # Compare guide segments and a straight line to equal forward progress.
            # The measured-point proxy holds attitude fixed. No inferred free space.
            tree=cKDTree(pts)
            def clearance(x):
                # A nearest hit yields an upper bound for the distance to the box.
                radius=tree.query(x)[0]+np.linalg.norm(half)+1e-8
                local=(pts[tree.query_ball_point(x,radius)]-x)@rot
                return np.linalg.norm(np.maximum(abs(local)-half,0),axis=1).min()
            r.update(scene=name,near=len(p),repeat_candidates=int(matches.sum()),
                     floor_height_m=meta['height_m'],guide_min_m='',straight_min_m='',
                     lateral_m='',vertical_m='',forward_m='',mocha_floor_proxy_m='',guide_front_m='',straight_front_m='')
            if int(r['guides'])==8:
                g=np.loadtxt(trial/'points.csv',delimiter=',',skiprows=1)[:,1:4]
                delta=g-pos
                station=delta@forward
                end=station[-1]
                k=np.argmin(abs(station-2))
                r.update(lateral_m=delta[k]@left,vertical_m=delta[k,2],forward_m=end)
                if end>0:
                    path=np.vstack([pos,g])
                    def sample(path):
                        for x,y in zip(path,path[1:]):
                            yield from np.linspace(x,y,1+int(np.ceil(np.linalg.norm(y-x)/.05)))
                    for label,line in [('guide',path),('straight',[pos,pos+forward*end])]:
                        query=[((x-pos)@forward,clearance(x)) for x in sample(line)]
                        r[label+'_min_m']=min(d for _,d in query)
                        r[label+'_front_m']=min((d for t,d in query if .6<=t<=3.2),default='')
            if (trial/'trajectory.csv').exists():
                x=np.loadtxt(trial/'trajectory.csv',delimiter=',',skiprows=1)[:,1:4]
                r['mocha_floor_proxy_m']=float(residual(x,plane).min()-half[2])
            results.append(r)
        del aligned,a
    summary=dict(flight_authorized=False,static_only=True,clearance_m=margin,scenes={})
    for name in sorted({r['scene'] for r in results}):
        group=[r for r in results if r['scene']==name]
        summary['scenes'][name]=dict(requests=len(group),near=group[0]['near'],
            repeat_candidates=group[0]['repeat_candidates'],floor_height_m=group[0]['floor_height_m'],
            solved=sum(int(r['solved']) for r in group),passed=sum(int(r['passed']) for r in group),
            reasons={k:sum(r['reason']==k for r in group) for k in sorted({r['reason'] for r in group})})
    baseline={(r['arm'],r['frame']):r for r in results if r['scene']=='clear'}
    for r in results:
        ref=baseline[r['arm'],r['frame']]
        for key in ('lateral_m','vertical_m'):
            r['delta_'+key]=r[key]-ref[key] if '' not in (r[key],ref[key]) else ''
    table(Path('comparison.csv'),results)
    Path('summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))

if __name__=='__main__':
    {'prepare':prepare,'summarize':summarize}[sys.argv[1]]()

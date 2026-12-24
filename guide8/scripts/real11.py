"""Offline attribution only. A matched return is ambiguous, never evidence of free space."""
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import yaml

root=Path(__file__).resolve().parents[2]
config=yaml.safe_load((root/'src/realflight_modules/faster-lio/config/mid360.yaml').read_text())['mapping']
R=np.reshape(config['extrinsic_R'],(3,3))
T=np.array(config['extrinsic_T'])
half=np.array([.275,.275,.089])
margin=.02
names=['sample','sample1']

def blocked(p):
    return np.linalg.norm(np.maximum(abs(p)-half,0),axis=1)<=margin

def match(p,ref,frames):
    tree=cKDTree(ref)
    return np.array([len(np.unique(frames[j]))>=5 for j in tree.query_ball_point(p,.012)],bool)

def fit_floor(x):
    # World z = ax + by + c. Restrict to low, spatially distributed observations.
    x=x[(x[:,2]>-.35)&(x[:,2]<-.045)]
    if len(x)<500:raise ValueError('Insufficient floor points')
    rng=np.random.default_rng(11)
    sub=x[rng.choice(len(x),min(len(x),4000),replace=False)]
    best=0
    for _ in range(160):
        q=sub[rng.choice(len(sub),3,replace=False)]
        M=np.c_[q[:,:2],np.ones(3)]
        if abs(np.linalg.det(M))<.1:continue
        a=np.linalg.solve(M,q[:,2])
        if np.linalg.norm(a[:2])>.1:continue
        n=np.count_nonzero(abs(residual(sub,a))<.018)
        if n>best:best=n;plane=a
    if best<len(sub)*.25:raise ValueError('No dominant low plane')
    for _ in range(3):
        q=x[abs(residual(x,plane))<.018]
        if len(q)<300 or np.linalg.eigvalsh(np.cov(q[:,:2].T))[0]<.04:raise ValueError('Poor floor extent')
        plane=np.linalg.lstsq(np.c_[q[:,:2],np.ones(len(q))],q[:,2],rcond=None)[0]
    return plane

def residual(x,plane):
    return x[:,2]-x[:,:2]@plane[:2]-plane[2]

def read(name):
    a=dict(np.load(name+'.npz'))
    order=np.argsort(a['ticks'],kind='stable')
    a['ticks']=a['ticks'][order]
    a['xyz']=a['xyz'][order]
    a['reg']=np.split(a['reg'],a['count'].cumsum()[:-1])
    a['rot']=Rotation.from_quat(a['pose'][:,3:]).as_matrix()
    assert np.linalg.norm(np.ptp(a['pose'][:,:3],axis=0))<.05
    a['ends']=np.searchsorted(a['ticks'],a['stamps'],side='right')
    return a

def deskew(a):
    # Constant angular velocity between adjacent poses, identical to short-arc slerp.
    stamps,rot,pos=a['stamps'],a['rot'],a['pose'][:,:3]
    output=np.full(a['xyz'].shape,np.nan)
    for i,(l,h) in enumerate(zip(a['ends'],a['ends'][1:])):
        dt=stamps[i+1]-stamps[i]
        assert 0<dt<=200000000
        u=((a['ticks'][l:h]-stamps[i])/dt)[:,None]
        v=a['xyz'][l:h]@R.T+T
        r=Rotation.from_matrix(rot[i].T@rot[i+1]).as_rotvec()
        theta=np.linalg.norm(r)
        if theta>0:
            w=r/theta
            cross=np.cross(w,v)
            v=v+np.sin(theta*u)*cross+(1-np.cos(theta*u))*np.cross(w,cross)
        output[l:h]=pos[i]+u*(pos[i+1]-pos[i])+v@rot[i].T
    return output

def near(a):
    p=a['xyz']@R.T+T
    m=blocked(p)
    return p[m],np.searchsorted(a['stamps'],a['ticks'][m])

def audit(name,ref):
    a=read(name)
    stamps,ends=a['stamps'],a['ends']
    pos,rot=a['pose'][:,:3],a['rot']
    plane=fit_floor(np.vstack(a['reg'][::2]))
    held=np.vstack(a['reg'][1::2])
    held=held[(held[:,2]>-.35)&(held[:,2]<-.045)]
    error=abs(residual(held,plane))
    center=-residual(pos,plane)
    guides={}
    with open(name+'.csv') as f:
        for r in csv.DictReader(f):
            guides.setdefault(int(r['stamp_ns']),[]).append([float(r[k]) for k in 'xyz'])
    near_pts,frames=near(a)
    selected=match(near_pts,*ref)
    np.savetxt(name+'-near.csv',np.c_[frames,near_pts,selected],delimiter=',',header='frame,x,y,z,candidate',comments='',fmt=['%d','%.6f','%.6f','%.6f','%d'])
    aligned=deskew(a)
    distances=[]
    rows=[]
    for i in range(4,len(pos)):
        stamp=stamps[i]
        g=np.asarray(guides[stamp])
        assert g.shape==(8,3)
        if i%7==4:
            raw=a['xyz'][ends[i-1]:ends[i]]
            tree=cKDTree(raw)
            reg=(a['reg'][i]-pos[i])@rot[i]
            reg=reg[np.linalg.norm(reg,axis=1)<4.7]
            distances.append([tree.query((reg-t)@r)[0] for t,r in
                              [(T,R),(T+[.05,0,0],R),(T,Rotation.from_euler('y',-15,degrees=True).as_matrix())]])
        lo=np.searchsorted(a['ticks'],stamp-199000000)
        raw=a['xyz'][lo:ends[i]]
        world=aligned[lo:ends[i]]
        assert np.isfinite(world).all()
        body=(world-pos[i])@rot[i]
        hits=(raw[blocked(body)]@R.T)+T
        excluded=match(hits,*ref)
        floor=abs(residual(world,plane))<=.02
        row=dict(frame=i,stamp_ns=stamp,start_hits=len(hits),remaining=int((~excluded).sum()),
                 floor_z=center[i],start_z=pos[i,2],ground_hits=0,other_hits=0,both=0)
        for v in g:
            q=(v-pos[i])@rot[i]
            mask=blocked(body-q)
            ground=np.any(floor&mask)
            other=np.any(~floor&mask)
            row['ground_hits']+=int(ground)
            row['other_hits']+=int(other)
            row['both']+=int(ground and other)
        rows.append(row)
    with open(name+'-frames.csv','w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    d=np.hstack(distances)
    paths=[]
    for file in sorted(Path(name).glob('*-?/trajectory.csv')):
        x=np.loadtxt(file,delimiter=',',skiprows=1)[:,1:4]
        paths.append(dict(case=file.parent.name,fixed_min_m=float(x[:,2].min()+.1-half[2]),
                          fitted_min_m=float(residual(x,plane).min()-half[2])))
    if paths:
        with open(name+'-ground.csv','w') as f:
            writer=csv.DictWriter(f,fieldnames=list(paths[0]))
            writer.writeheader()
            writer.writerows(paths)
    return dict(frames=len(rows),near_points=len(selected),candidate_points=int(selected.sum()),
                start_blocked=sum(r['start_hits']>0 for r in rows),remaining_blocked=sum(r['remaining']>0 for r in rows),
                plane=plane.tolist(),world_floor_m=float(np.median(center)),origin_height_m=float(np.median(pos[:,2]-center)),
                held_floor_inlier_fraction=float(np.mean(error<=.02)),held_median_abs_m=float(np.median(error)),
                alignment_median_mm=(np.median(d,axis=1)*1000).tolist(),aligned_within_15mm=np.mean(d<.015,axis=1).tolist(),
                **{k:sum(r[k] for r in rows) for k in ('ground_hits','other_hits','both')})

if __name__=='__main__':
    summary=dict(flight_authorized=False,diagnostic_only=True,alignment_order=['config','x_plus_5cm','pitch_negative'])
    for name,other in zip(names,names[::-1]):
        summary[name]=audit(name,near(read(other)))
        print(name,summary[name],flush=True)
    Path('summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')

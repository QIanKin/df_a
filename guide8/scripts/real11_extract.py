"""Decode the two static Noetic captures. Do not publish or modify messages."""
import struct
import sys
from pathlib import Path
import numpy as np
import rosbag

for path in map(Path, sys.argv[1:]):
    raw, poses, registered = [], {}, {}
    with rosbag.Bag(str(path)) as bag:
        for _, msg, _ in bag.read_messages(topics=['/livox/lidar'], raw=True):
            _, data, md5 = msg[:3]
            assert md5 == 'e4d6829bdfe657cb6c21a746c86b21a6'
            i = 16 + struct.unpack_from('<I',data,12)[0]
            base,count,lidar,n = struct.unpack_from('<QIB3xI',data,i)
            assert data[16:i]==b'livox_frame' and lidar==192 and count==n and len(data)==i+20+n*19
            a = np.frombuffer(data,'<u4,3<f4,u1,u1,u1',count=n,offset=i+20)
            xyz=a['f1']
            dist=np.linalg.norm(xyz,axis=1)
            ticks=a['f0'].astype('int64')
            assert ticks[0]==0 and ticks.max()==ticks[-1]<=200000000 and np.diff(ticks).min()>=-500000
            valid=(a['f4']<4)&np.isin(a['f3'],[0,16])&(dist>=.1)&(dist<=5)
            raw.append((base,xyz[valid],ticks[valid]+base))
        for _,o,_ in bag.read_messages(topics=['/laserMapping/odometry']):
            assert o.header.frame_id=='camera_init' and o.child_frame_id=='body'
            p=o.pose.pose.position
            q=o.pose.pose.orientation
            poses[o.header.stamp.to_nsec()]=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
        for _,c,_ in bag.read_messages(topics=['/laserMapping/cloud_registered']):
            assert not c.is_bigendian and c.header.frame_id=='camera_init'
            assert [(f.name,f.offset,f.datatype) for f in c.fields[:3]]==[('x',0,7),('y',4,7),('z',8,7)]
            pts=np.ndarray((c.height,c.width,3),'<f4',c.data,0,(c.row_step,c.point_step,4))
            registered[c.header.stamp.to_nsec()]=pts.reshape(-1,3).copy()
    stamps=sorted(poses)
    assert len(stamps)>200 and np.all(np.diff(stamps)>0) and np.all(np.diff([r[0] for r in raw])>0)
    clouds=[registered[k] for k in stamps]
    np.savez(path.stem+'.npz',stamps=stamps,pose=[poses[k] for k in stamps],
             reg=np.vstack(clouds),count=list(map(len,clouds)),xyz=np.vstack([r[1] for r in raw]),
             ticks=np.concatenate([r[2] for r in raw]))
    print(path,len(stamps),len(raw),flush=True)

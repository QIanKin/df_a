"""Export existing fixed FAST-LIO extrinsics. This does not estimate calibration."""
import argparse
import math
import os
import pathlib
import rosbag
import yaml

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag')
    p.add_argument('yaml',help='Active FAST-LIO YAML, with fixed lidar-to-IMU transformation')
    args=p.parse_args()
    cfg=yaml.safe_load(pathlib.Path(args.yaml).read_text())
    mapping=cfg['mapping']
    if mapping.get('extrinsic_est_en') is not False:
        p.error('Require a confirmed fixed extrinsic, not online estimation')
    t,R=mapping['extrinsic_T'],mapping['extrinsic_R']
    if len(t)!=3 or len(R)!=9 or not all(math.isfinite(x) for x in t+R):
        p.error('Invalid extrinsic_T or extrinsic_R')
    rows=[R[i:i+3] for i in (0,3,6)]
    if any(abs(sum(x*y for x,y in zip(a,b))-(i==j))>1e-5
           for i,a in enumerate(rows) for j,b in enumerate(rows)):
        p.error('Rotation is not orthonormal')
    a,b,c,d,e,f,g,h,i=R
    if a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)<0:
        p.error('Reflection in rotation')
    raw=os.getenv('GUIDE8_RAW','/livox/lidar')
    odom=os.getenv('GUIDE8_ODOM','/laserMapping/odometry')
    cloud=os.getenv('GUIDE8_CLOUD','/laserMapping/cloud_registered')
    world=os.getenv('GUIDE8_WORLD','camera_init')
    body=os.getenv('GUIDE8_BODY','body')
    if cfg.get('common',{}).get('lid_topic',raw)!=raw:
        p.error('Configured Livox topic mismatch')
    frames=set()
    found=set()
    with rosbag.Bag(args.bag,'r') as bag:
        for topic,m,_ in bag.read_messages(topics=[raw,odom,cloud]):
            found.add(topic)
            if topic==raw:
                if m._type not in ('livox_ros_driver2/CustomMsg','livox_ros_driver/CustomMsg'):
                    p.error('Raw Livox CustomMsg required')
                frames.add((m.header.frame_id,m.lidar_id))
            elif m.header.frame_id!=world or (topic==odom and m.child_frame_id!=body):
                p.error('World or body frame mismatch')
    if len(found)!=3 or len(frames)!=1:
        p.error('Require one LiDAR ID/frame, registered cloud and odometry')
    lidar,lid=frames.pop()
    if any(not x or len(x.split())!=1 for x in (world,body,lidar)) or world in (body,lidar):
        p.error('Invalid frame names')
    dest=pathlib.Path(args.bag).resolve().with_name('body_from_lidar.txt')
    with dest.open('x') as file:
        print(world,body,lidar,lid,*t,*R,file=file)
    print(dest)

if __name__=='__main__':
    main()

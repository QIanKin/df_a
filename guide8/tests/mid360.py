"""ROS1 bag integration check, generated locally without a driver or master."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from genpy.dynamic import generate_dynamic
import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.point_cloud2 import create_cloud_xyz32

root=Path(__file__).resolve().parents[1]
sep='\n'+'='*80+'\nMSG: '
schema="""std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver2/CustomPoint[] points"""
schema+=sep+'std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id'
schema+=sep+"""livox_ros_driver2/CustomPoint
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
types=generate_dynamic('livox_ros_driver2/CustomMsg',schema)
Raw=types['livox_ros_driver2/CustomMsg']
Point=types['livox_ros_driver2/CustomPoint']

def sample(ns,i):
    o=Odometry()
    o.header.stamp=rospy.Time(ns//10**9,ns%10**9)
    o.header.frame_id='camera_init'
    o.child_frame_id='body'
    o.pose.pose.position.x=.01*i
    o.pose.pose.orientation.w=1
    c=create_cloud_xyz32(o.header,[(3,j*.001,.25) for j in range(600)])
    m=Raw()
    m.header.stamp=o.header.stamp
    m.header.frame_id='livox_frame'
    m.timebase=ns
    for j in range(600):
        h=Point()
        h.x=2.9-i*.01-j*.00001
        h.y=j*.001
        h.z=.25
        h.offset_time=j*100000
        h.tag=16
        h.line=j%4
        m.points.append(h)
    m.point_num=len(m.points)
    return m,o,c

def write(path,fault):
    with rosbag.Bag(str(path),'w') as bag:
        for i in range(7):
            m,o,c=sample(10000000000+i*100000000,i)
            if fault=='wrong_id':m.lidar_id=7
            if fault=='invalid_time':m.timebase+=10000000
            if fault=='interleaved':m.points[7],m.points[11]=m.points[11],m.points[7]
            if fault=='large_jump':m.points[10].offset_time=0
            if fault=='unordered':m.points[-1].offset_time=0
            if fault=='bad_count':m.point_num-=1
            if fault=='bad_tags':
                for h in m.points:h.tag=48
            if fault=='wrong_frame':c.header.frame_id='other'
            if fault=='missing': m=None
            if m:bag.write('/livox/lidar',m,o.header.stamp+rospy.Duration(.06))
            bag.write('/laserMapping/odometry',o,o.header.stamp)
            bag.write('/laserMapping/cloud_registered',c,o.header.stamp)

def run(folder):
    yaml=folder/'fixture.yaml'
    yaml.write_text('mapping: {extrinsic_est_en: false, extrinsic_T: [0.1,0,0], extrinsic_R: [1,0,0,0,1,0,0,0,1]}\n')
    bag=folder/'fixture.bag'
    write(bag,None)
    env={k:v for k,v in os.environ.items() if not k.startswith('GUIDE8_')}
    subprocess.run([sys.executable,str(root/'scripts/calibrate.py'),str(bag),str(yaml)],check=True,env=env)
    cal=folder/'body_from_lidar.txt'
    ws=Path(sys.argv[1]).resolve()
    model=root/'models/direct.onnx'
    cmd=[str(ws/'devel/lib/diff_planner/guide8_shadow'),'--replay',str(model),'direct',str(bag),
         '/laserMapping/cloud_registered','/laserMapping/odometry','camera_init','body']
    for fault in ('registered','valid','interleaved','large_jump','wrong_id','invalid_time','unordered','bad_count','bad_tags','wrong_frame','missing'):
        write(bag,fault)
        out=folder/fault
        out.mkdir()
        extra=[] if fault=='registered' else ['/livox/lidar',str(cal)]
        proc=subprocess.run(cmd+extra,cwd=out,stderr=subprocess.PIPE)
        stats=json.loads((out/'summary.json').read_text())
        assert stats['flight_authorized'] is False
        if fault in ('registered','valid','interleaved'):
            assert proc.returncode==0 and stats['predictions']==3
            rows=list(csv.DictReader((out/'mid360.csv').read_text().splitlines()))
            assert all(int(r['rays'])==(1200 if fault in ('valid','interleaved') else 0) for r in rows),rows
            assert len(rows)==3 and all(r["guide_states"]=="U"*8 for r in rows)
            with rosbag.Bag(str(out/'view.bag')) as view:
                assert set(view.get_type_and_topic_info().topics)=={'/guide8_replay/cloud','/guide8_shadow/markers'}
                for _,m,_ in view.read_messages(topics=['/guide8_shadow/markers']):
                    lines=m.markers[-1]
                    assert len(m.markers[1].colors)==8
                    if fault in ('valid','interleaved'):
                        assert lines.points and all(abs(p.x-3)<1e-5 for p in lines.points[1::2])
                    else:assert not lines.points
        else:
            assert proc.returncode!=0 and stats['frames_with_rays']==stats['supported_probes']==0, fault
    cal.write_text('camera_init body livox_frame 0 0 0 0 -1 0 0 0 1 0 0 0 1\n')
    proc=subprocess.run(cmd+extra,cwd=folder,stderr=subprocess.PIPE)
    assert proc.returncode and b'calibration' in proc.stderr
    print('MID360_BAG_OK')

if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:run(Path(tmp))

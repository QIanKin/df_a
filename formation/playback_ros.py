#!/usr/bin/env python3
"""Replay verified offline plans as ROS1 markers and odometry."""
import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    arguments = parser.parse_args(rospy.myargv()[1:])
    config = json.loads((arguments.directory/'scenario.json').read_text())
    metrics = json.loads((arguments.directory/'metrics.json').read_text())
    if not metrics['passed']:
        raise RuntimeError('Trajectory did not pass validation')
    for name, key in [('trajectory.csv','trajectory_sha256'), ('scenario.json','scenario_sha256')]:
        if hashlib.sha256((arguments.directory/name).read_bytes()).hexdigest() != metrics[key]:
            raise RuntimeError('Result changed after validation: '+name)
    with (arguments.directory/'trajectory.csv').open() as source:
        rows = list(csv.DictReader(source))
    frames = [rows[i:i+3] for i in range(0, len(rows), 3)]
    times = [float(frame[0]['time']) for frame in frames]
    rospy.init_node('formation_playback')
    markers = rospy.Publisher('/formation/markers', MarkerArray, queue_size=1, latch=True)
    odometry = [rospy.Publisher(f'/formation/drone_{i}/odom', Odometry, queue_size=1) for i in range(3)]
    colors = [(0.15,0.38,0.92),(0.02,0.6,0.4),(0.85,0.45,0.05)]

    def marker(identifier, kind):
        message = Marker()
        message.header.frame_id = 'world'
        message.header.stamp = rospy.Time.now()
        message.ns = 'formation'
        message.id = identifier
        message.type = kind
        message.action = Marker.ADD
        message.pose.orientation.w = 1
        message.color.a = 1
        return message

    static = []
    for index, box in enumerate(config['boxes']):
        message = marker(100+index, Marker.CUBE)
        message.pose.position = Point(*[(box[i]+box[i+3])/2 for i in range(3)])
        message.scale.x, message.scale.y, message.scale.z = [box[i+3]-box[i] for i in range(3)]
        message.color.r = message.color.g = message.color.b = 0.65
        static.append(message)
    for drone in range(3):
        message = marker(200+drone, Marker.LINE_STRIP)
        message.scale.x = 0.025
        message.color.r, message.color.g, message.color.b = colors[drone]
        message.points = [Point(*[float(frame[drone][axis]) for axis in ['x','y','z']]) for frame in frames[::5]]
        static.append(message)
    start = rospy.Time.now()
    rate = rospy.Rate(30)
    while not rospy.is_shutdown():
        elapsed = min((rospy.Time.now()-start).to_sec(), times[-1])
        frame = frames[max(0, bisect.bisect_right(times, elapsed)-1)]
        messages = list(static)
        points = []
        now = rospy.Time.now()
        for drone, row in enumerate(frame):
            point = Point(*[float(row[axis]) for axis in ['x','y','z']])
            points.append(point)
            message = marker(drone, Marker.SPHERE)
            message.pose.position = point
            message.scale.x = message.scale.y = message.scale.z = config['radius']*2
            message.color.r, message.color.g, message.color.b = colors[drone]
            messages.append(message)
            state = Odometry()
            state.header.frame_id = 'world'
            state.header.stamp = now
            state.child_frame_id = f'drone_{drone}'
            state.pose.pose.position = point
            yaw = math.atan2(float(row['vy']), float(row['vx']))
            state.pose.pose.orientation.z = math.sin(yaw/2)
            state.pose.pose.orientation.w = math.cos(yaw/2)
            state.twist.twist.linear.x = float(row['vx'])
            state.twist.twist.linear.y = float(row['vy'])
            state.twist.twist.linear.z = float(row['vz'])
            odometry[drone].publish(state)
        edges = marker(10, Marker.LINE_STRIP)
        edges.scale.x = 0.035
        edges.color.r = edges.color.g = edges.color.b = 0.25
        edges.points = points+[points[0]]
        messages.append(edges)
        markers.publish(MarkerArray(markers=messages))
        rate.sleep()


if __name__ == '__main__':
    main()

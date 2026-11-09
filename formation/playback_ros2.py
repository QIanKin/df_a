#!/usr/bin/env python3
"""Replay recorded formation odometry in ROS 2 RViz."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.utilities import remove_ros_args
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from check_ros_execution import interpolate
from run import height_bounds
from voxel_map import voxel_marker_groups


COLORS = ((0.15, 0.38, 0.92), (0.02, 0.60, 0.40), (0.85, 0.45, 0.05))


def load_recording(directory):
    execution = json.loads((directory/'ros_execution_metrics.json').read_text())
    if not execution['passed']:
        raise ValueError('ROS execution failed its endpoint check')
    config = json.loads((directory/'scenario.json').read_text())
    duration = json.loads((directory/'metrics.json').read_text())['duration']
    times, tracks = [[], [], []], [[], [], []]
    with (directory/'ros_execution.csv').open(newline='') as source:
        for row in csv.DictReader(source):
            drone = int(row['drone'])
            times[drone].append(float(row['stamp'])-execution['trajectory_start'])
            tracks[drone].append([float(row[axis]) for axis in ('x', 'y', 'z')])
    for ts in times:
        if len(ts) < 2 or ts[0] > 0 or ts[-1] < duration or any(b <= a for a, b in zip(ts, ts[1:])):
            raise ValueError('Incomplete or unordered ROS odometry')
    return config, duration, times, tracks


def marker(identifier, shape, color):
    msg = Marker()
    msg.header.frame_id = 'world'
    msg.ns = 'formation'
    msg.id, msg.type, msg.action = identifier, shape, Marker.ADD
    msg.pose.orientation.w = 1.0
    msg.color.r, msg.color.g, msg.color.b = color
    msg.color.a = 1.0
    return msg


def point(coords):
    return Point(x=coords[0], y=coords[1], z=coords[2])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--loop', action='store_true')
    args = parser.parse_args(remove_ros_args()[1:])
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error('--speed must be positive and finite')
    config, duration, times, tracks = load_recording(args.directory)
    altitude_limits = height_bounds(config)
    show_altitude = altitude_limits is not None
    rclpy.init()
    ros_node = rclpy.create_node('formation_recording_playback')
    publisher = ros_node.create_publisher(MarkerArray, '/formation/markers', 10)
    broadcaster = StaticTransformBroadcaster(ros_node)
    frame = TransformStamped()
    frame.header.frame_id, frame.child_frame_id = 'world', 'formation_replay_origin'
    frame.header.stamp = ros_node.get_clock().now().to_msg()
    frame.transform.rotation.w = 1.0
    broadcaster.sendTransform(frame)

    static = []
    is_cloud = 'point_cloud' in config
    if is_cloud:
        for index, (size, centers) in enumerate(voxel_marker_groups(config['boxes'])):
            wall = marker(1000+index, Marker.CUBE_LIST, (0.46, 0.54, 0.62))
            wall.scale.x, wall.scale.y, wall.scale.z = size
            wall.points = [point(center) for center in centers]
            static.append(wall)
    for index, box in enumerate([] if is_cloud else config['boxes']):
        low_wall = show_altitude and box[5] < altitude_limits[1]
        overhead = box[2] > config['height']
        color = (0.95, 0.50, 0.16) if low_wall else (0.38, 0.44, 0.52)
        if overhead:
            color = (0.31, 0.54, 0.72)
        wall = marker(100+index, Marker.CUBE, color)
        if overhead:
            wall.color.a = 0.45
        wall.pose.position = point([(box[a]+box[a+3])/2 for a in range(3)])
        wall.scale.x, wall.scale.y, wall.scale.z = [float(box[a+3]-box[a]) for a in range(3)]
        static.append(wall)
    drones = []
    for i, color in enumerate(COLORS):
        path = marker(200+i, Marker.LINE_STRIP, color)
        path.scale.x = 0.04
        path.points = [point(interpolate(times[i], tracks[i], duration*k/240)) for k in range(241)]
        static.append(path)
        drone = marker(i, Marker.SPHERE, color)
        drone.scale.x = drone.scale.y = drone.scale.z = config['radius']*2
        drones.append(drone)
    outline = marker(10, Marker.LINE_STRIP, (0.17, 0.23, 0.31))
    outline.scale.x = 0.035
    caption = marker(11, Marker.TEXT_VIEW_FACING, (0.12, 0.20, 0.30))
    caption.pose.position = point([-5.0, 4.0, 3.0] if show_altitude else [-8.0, 4.0, 1.8])
    caption.scale.z = 0.44
    if show_altitude:
        xmin = min(p[0] for track in tracks for p in track)
        xmax = max(p[0] for track in tracks for p in track)
        if xmax-xmin > 26:
            caption.pose.position = point([xmin+0.15*(xmax-xmin), 4.0, 3.0])
            caption.scale.z = 0.70
    start = None

    def publish():
        nonlocal start
        now = time.monotonic()
        if start is None and publisher.get_subscription_count():
            start = now+1.5
        elapsed = max(0.0, now-start)*args.speed if start is not None else 0.0
        if args.loop:
            elapsed %= duration+2.0
        elapsed = min(elapsed, duration)
        positions = [point(interpolate(ts, track, elapsed)) for ts,track in zip(times, tracks)]
        for drone, pos in zip(drones, positions):
            drone.pose.position = pos
        outline.points = positions+[positions[0]]
        caption.text = f'Formation replay  {elapsed:04.1f} / {duration:.1f} s'
        if show_altitude:
            caption.text = f'Altitude {sum(p.z for p in positions)/3:.2f} m  |  {elapsed:04.1f} / {duration:.1f} s'
        publisher.publish(MarkerArray(markers=static+drones+[outline, caption]))

    ros_node.create_timer(1/30, publish)
    try:
        rclpy.spin(ros_node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        ros_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

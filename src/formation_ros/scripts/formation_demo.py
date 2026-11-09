#!/usr/bin/env python3
"""Plan jointly, publish synchronized polynomials, observe the original simulators."""
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import threading

import rospkg
import roslib.packages
import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger, TriggerResponse
from traj_utils.msg import PolyTraj
from visualization_msgs.msg import Marker, MarkerArray


class FormationDemo:
    def __init__(self):
        self.root = Path(rospkg.RosPack().get_path('formation_ros')).resolve().parents[1]
        self.scenario = rospy.get_param('~scenario', 'narrow')
        if self.scenario not in {path.stem for path in (self.root/'formation/scenarios').glob('*.json')}:
            raise ValueError('Unsupported scenario')
        self.manual_deformation = rospy.get_param('~manual_deformation', False)
        name = self.scenario if self.manual_deformation else self.scenario+'_auto'
        self.directory = self.root/'formation/results'/name
        self.lock = threading.RLock()
        self.positions = {}
        self.started = False
        self.start_time = None
        self.completed = False
        self.static_markers = []
        self.trace = None
        self.metrics = None
        self.goals = []
        self.colors = [(0.15, 0.38, 0.92), (0.02, 0.60, 0.40), (0.85, 0.45, 0.05)]
        self.status = rospy.Publisher('/formation/status', String, queue_size=1, latch=True)
        self.visualization = rospy.Publisher('/formation/markers', MarkerArray, queue_size=1)
        self.trajectories = [rospy.Publisher('/drone_%d_planning/trajectory' % i, PolyTraj, queue_size=1) for i in range(3)]
        self.heartbeats = [rospy.Publisher('/drone_%d_traj_server/heartbeat' % i, Empty, queue_size=1) for i in range(3)]
        self.subscribers = [rospy.Subscriber('/formation/drone_%d/odom' % i, Odometry, self.odometry, callback_args=i, queue_size=20) for i in range(3)]
        self.heartbeat_timer = rospy.Timer(rospy.Duration(0.1), self.heartbeat)
        self.display_timer = rospy.Timer(rospy.Duration(0.05), self.display)
        self.service = rospy.Service('/formation/start', Trigger, self.plan)
        rospy.on_shutdown(self.close)
        self.publish_status('ready')
        if rospy.get_param('~auto_start', True):
            self.start_timer = rospy.Timer(rospy.Duration(2.0), self.plan, oneshot=True)

    def publish_status(self, phase, **values):
        self.status.publish(String(data=json.dumps(dict(phase=phase, scenario=self.scenario, **values))))

    def heartbeat(self, _event):
        for publisher in self.heartbeats:
            publisher.publish(Empty())

    def odometry(self, message, drone):
        point = message.pose.pose.position
        with self.lock:
            self.positions[drone] = (point.x, point.y, point.z)
            if self.trace is not None:
                self.trace.write('%.9f,%d,%.12f,%.12f,%.12f\n' % (message.header.stamp.to_sec(), drone, point.x, point.y, point.z))

    def plan(self, _request):
        with self.lock:
            if self.started:
                return TriggerResponse(success=False, message='Restart the demo to reset all simulator initial states.')
            self.started = True
        try:
            self.publish_status('planning')
            self.directory.mkdir(parents=True, exist_ok=True)
            (self.directory/'ros_execution_metrics.json').unlink(missing_ok=True)
            backends = roslib.packages.find_node('formation_ros', 'formation_planner')
            if not backends:
                raise RuntimeError('Joint backend is missing. Build the formation_ros catkin package.')
            backend = Path(backends[0])
            command = [sys.executable, str(self.root/'formation/run.py'), '--scenario', self.scenario, '--planner', str(backend)]
            if self.manual_deformation:
                command.append('--manual-deformation')
            result = subprocess.run(command, capture_output=True, text=True, timeout=120)
            (self.directory/'ros_planning.log').write_text(result.stdout+result.stderr)
            if result.returncode:
                raise RuntimeError('Joint planner failed. See ros_planning.log')
            self.metrics = json.loads((self.directory/'metrics.json').read_text())
            if not self.metrics['passed']:
                raise RuntimeError('Trajectory validation failed')
            for name, key in [('trajectory.csv', 'trajectory_sha256'), ('polynomials.json', 'polynomials_sha256')]:
                digest = hashlib.sha256((self.directory/name).read_bytes()).hexdigest()
                if digest != self.metrics[key]:
                    raise RuntimeError('Validated output changed: '+name)
            polynomials = json.loads((self.directory/'polynomials.json').read_text())['drones']
            with (self.directory/'trajectory.csv').open() as source:
                rows = list(csv.DictReader(source))
            initial = [[float(row[k]) for k in ['x', 'y', 'z']] for row in rows[:3]]
            self.goals = [[float(row[k]) for k in ['x', 'y', 'z']] for row in rows[-3:]]
            deadline = rospy.Time.now()+rospy.Duration(15)
            while not rospy.is_shutdown():
                with self.lock:
                    ready = len(self.positions) == 3
                if ready and all(publisher.get_num_connections() for publisher in self.trajectories):
                    break
                if rospy.Time.now() > deadline:
                    raise RuntimeError('Missing trajectory servers or simulated odometry')
                rospy.sleep(0.1)
            with self.lock:
                for drone in range(3):
                    if math.sqrt(sum((self.positions[drone][a]-initial[drone][a])**2 for a in range(3))) > 0.02:
                        raise RuntimeError('Simulator initial state differs from guide; update launch initial positions.')
            self.prepare_visualization(rows)
            messages = []
            start = rospy.Time.now()+rospy.Duration(1)
            for drone, polynomial in enumerate(polynomials):
                message = PolyTraj()
                message.drone_id = drone
                message.traj_id = 1
                message.start_time = start
                message.order = 5
                message.duration = polynomial['durations']
                message.coef_x, message.coef_y, message.coef_z = polynomial['coefficients']
                messages.append(message)
            with self.lock:
                self.trace = (self.directory/'ros_execution.csv').open('w', buffering=1)
                self.trace.write('stamp,drone,x,y,z\n')
                self.start_time = start
                for publisher, message in zip(self.trajectories, messages):
                    publisher.publish(message)
            self.publish_status('executing', start_time=start.to_sec(), duration=self.metrics['duration'])
            return TriggerResponse(success=True, message='Three synchronized polynomial trajectories published')
        except Exception as error:
            rospy.logerr(str(error))
            self.publish_status('error', message=str(error))
            with self.lock:
                self.started = False
            return TriggerResponse(success=False, message=str(error))

    def marker(self, identifier, kind):
        result = Marker()
        result.header.frame_id = 'world'
        result.header.stamp = rospy.Time.now()
        result.ns = 'formation'
        result.id = identifier
        result.type = kind
        result.action = Marker.ADD
        result.pose.orientation.w = 1
        result.color.a = 1
        return result

    def prepare_visualization(self, rows):
        config = json.loads((self.directory/'scenario.json').read_text())
        self.radius = config['radius']
        markers = []
        is_cloud = 'point_cloud' in config
        if is_cloud:
            sys.path.insert(0, str(self.root/'formation'))
            from voxel_map import voxel_marker_groups
            for index, (size, centers) in enumerate(voxel_marker_groups(config['boxes'])):
                marker = self.marker(1000+index, Marker.CUBE_LIST)
                marker.scale.x, marker.scale.y, marker.scale.z = size
                marker.color.r, marker.color.g, marker.color.b = (0.46,0.54,0.62)
                marker.points = [Point(*center) for center in centers]
                markers.append(marker)
        for index, box in enumerate([] if is_cloud else config['boxes']):
            marker = self.marker(100+index, Marker.CUBE)
            marker.pose.position = Point(*[(box[i]+box[i+3])/2 for i in range(3)])
            marker.scale.x, marker.scale.y, marker.scale.z = [box[i+3]-box[i] for i in range(3)]
            marker.color.r = marker.color.g = marker.color.b = 0.65
            markers.append(marker)
        for drone in range(3):
            marker = self.marker(200+drone, Marker.LINE_STRIP)
            marker.scale.x = 0.025
            marker.color.r, marker.color.g, marker.color.b = self.colors[drone]
            marker.points = [Point(*[float(row[k]) for k in ['x', 'y', 'z']]) for row in rows[drone::15]]
            markers.append(marker)
        with self.lock:
            self.static_markers = markers

    def display(self, _event):
        with self.lock:
            if self.start_time is None or len(self.positions) < 3:
                return
            positions = [self.positions[i] for i in range(3)]
            messages = list(self.static_markers)
        for drone, position in enumerate(positions):
            marker = self.marker(drone, Marker.SPHERE)
            marker.pose.position = Point(*position)
            marker.scale.x = marker.scale.y = marker.scale.z = self.radius*2
            marker.color.r, marker.color.g, marker.color.b = self.colors[drone]
            messages.append(marker)
        edges = self.marker(10, Marker.LINE_STRIP)
        edges.scale.x = 0.035
        edges.color.r = edges.color.g = edges.color.b = 0.25
        edges.points = [Point(*p) for p in positions+[positions[0]]]
        messages.append(edges)
        self.visualization.publish(MarkerArray(markers=messages))
        if not self.completed and (rospy.Time.now()-self.start_time).to_sec() > self.metrics['duration']+1:
            error = max(math.sqrt(sum((p[a]-g[a])**2 for a in range(3))) for p,g in zip(positions,self.goals))
            summary = dict(final_position_error=error, passed=error < 0.03, trajectory_start=self.start_time.to_sec())
            (self.directory/'ros_execution_metrics.json').write_text(json.dumps(summary, indent=2))
            with self.lock:
                if self.trace is not None:
                    self.trace.close()
                    self.trace = None
            self.completed = True
            self.publish_status('complete', **summary)

    def close(self):
        with self.lock:
            if self.trace is not None:
                self.trace.close()
                self.trace = None


if __name__ == '__main__':
    rospy.init_node('formation_demo')
    demo = FormationDemo()
    rospy.spin()

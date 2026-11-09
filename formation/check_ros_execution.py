#!/usr/bin/env python3
"""Align recorded ROS odometry to common timestamps and assess execution."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

from run import box_distance, height_bounds
from voxel_map import BoxLookup


def interpolate(times, positions, time):
    index = max(0, min(len(times)-2, bisect.bisect_right(times, time)-1))
    fraction = (time-times[index])/(times[index+1]-times[index])
    return [a+(b-a)*fraction for a,b in zip(positions[index],positions[index+1])]


def check(directory):
    config = json.loads((directory/'scenario.json').read_text())
    planned = json.loads((directory/'metrics.json').read_text())
    execution = json.loads((directory/'ros_execution_metrics.json').read_text())
    starts = execution['trajectory_start']
    actual_times, actual_positions = [[],[],[]], [[],[],[]]
    with (directory/'ros_execution.csv').open() as source:
        for row in csv.DictReader(source):
            drone = int(row['drone'])
            actual_times[drone].append(float(row['stamp'])-starts)
            actual_positions[drone].append([float(row[k]) for k in ['x','y','z']])
    for times in actual_times:
        if len(times)<2 or times[0]>0 or times[-1]<planned['duration']:
            raise ValueError('ROS trace does not cover the complete execution')
        if any(b<=a for a,b in zip(times,times[1:])):
            raise ValueError('ROS odometry timestamps are not strictly increasing')
    reference_times, reference_positions = [[],[],[]], [[],[],[]]
    with (directory/'trajectory.csv').open() as source:
        for row in csv.DictReader(source):
            drone = int(row['drone'])
            reference_times[drone].append(float(row['time']))
            reference_positions[drone].append([float(row[k]) for k in ['x','y','z']])
    maximum_error = squared_error = 0.0
    minimum_separation = minimum_clearance = math.inf
    lookup = BoxLookup(config['boxes'],1.0) if 'point_cloud' in config else None
    minimum_height, maximum_height, height_difference = math.inf, -math.inf, 0.0
    count = math.ceil(planned['duration']/0.01)
    for index in range(count+1):
        time = planned['duration']*index/count
        positions = [interpolate(actual_times[i],actual_positions[i],time) for i in range(3)]
        references = [interpolate(reference_times[i],reference_positions[i],time) for i in range(3)]
        heights = [position[2] for position in positions]
        minimum_height = min(minimum_height, *heights)
        maximum_height = max(maximum_height, *heights)
        height_difference = max(height_difference, max(heights)-min(heights))
        for position, reference in zip(positions,references):
            error = math.dist(position,reference)
            maximum_error = max(maximum_error,error)
            squared_error += error*error
            if lookup is None:
                for box in config['boxes']:
                    minimum_clearance = min(minimum_clearance,box_distance(position,box))
            else:
                minimum_clearance = min(minimum_clearance,lookup(position,box_distance))
        for a in range(3):
            for b in range(a+1,3):
                minimum_separation = min(minimum_separation,math.dist(positions[a],positions[b]))
    metrics = dict(maximum_tracking_error=maximum_error,
                   tracking_rmse=math.sqrt(squared_error/(3*(count+1))),
                   minimum_separation=minimum_separation,
                   minimum_obstacle_clearance=minimum_clearance if config['boxes'] else None,
                   final_position_error=execution['final_position_error'])
    metrics['passed'] = (execution['passed'] and maximum_error<0.1
                         and minimum_separation>=config['separation']
                         and minimum_clearance>=config['radius'])
    altitude_limits = height_bounds(config)
    if altitude_limits:
        low, high = altitude_limits
        metrics.update(minimum_height=minimum_height, maximum_height=maximum_height,
                       maximum_height_difference=height_difference)
        metrics['passed'] = (metrics['passed'] and low <= minimum_height <= maximum_height <= high
                             and height_difference <= 0.03)
    (directory/'ros_validation.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    return metrics


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    arguments = parser.parse_args()
    result = check(arguments.directory)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['passed'] else 2)

#!/usr/bin/env python3
"""Generate repeatable guides, run the joint C++ optimizer and validate its output."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent


def smooth_step(value):
    value = min(1.0, max(0.0, value))
    return value**3 * (10 - 15 * value + 6 * value**2)


def generate(config, directory):
    directory.mkdir(parents=True, exist_ok=True)
    # A failed new run must not retain a previous successful acceptance result.
    for name in ['metrics.json', 'preview.html']:
        (directory/name).unlink(missing_ok=True)
    pieces = config['pieces']
    side = config['side_length']
    triangle = [(side/math.sqrt(3), 0), (-side/(2*math.sqrt(3)), side/2),
                (-side/(2*math.sqrt(3)), -side/2)]
    column = [(side, 0), (0, 0), (-side, 0)]
    guides = [[], [], []]
    for node in range(pieces + 1):
        center_x = -10 + 20 * node/pieces
        beta = 0.0
        if config['deform']:
            beta = smooth_step((center_x+7)/3) * smooth_step((7-center_x)/3)
        for drone in range(3):
            forward = (1-beta)*triangle[drone][0] + beta*column[drone][0]
            lateral = (1-beta)*triangle[drone][1] + beta*column[drone][1]
            guides[drone].append([center_x+forward, lateral, config['height']])
    settings = [pieces, config['radius'], config['separation'], config['max_velocity'], config['max_acceleration']]
    (directory/'settings.txt').write_text(' '.join(map(str, settings))+'\n')
    (directory/'guides.txt').write_text(''.join(' '.join(map(str, p))+'\n' for guide in guides for p in guide))
    (directory/'boxes.txt').write_text(''.join(' '.join(map(str, box))+'\n' for box in config['boxes']))
    (directory/'scenario.json').write_text(json.dumps(config, indent=2)+'\n')


def box_distance(point, box):
    offsets = [max(box[i]-point[i], 0, point[i]-box[i+3]) for i in range(3)]
    outside = math.sqrt(sum(value*value for value in offsets))
    if outside:
        return outside
    return -min(min(point[i]-box[i], box[i+3]-point[i]) for i in range(3))


def validate(config, directory):
    with (directory/'trajectory.csv').open() as source:
        rows = list(csv.DictReader(source))
    if not rows or len(rows) % 3:
        raise ValueError('Incomplete trajectory export')
    minimum_separation = math.inf
    minimum_clearance = math.inf
    maximum_velocity = maximum_acceleration = maximum_height_error = 0.0
    formation_squared = []
    final_formation_squared = []
    duration = float(rows[-1]['time'])
    for offset in range(0, len(rows), 3):
        group = rows[offset:offset+3]
        if [int(row['drone']) for row in group] != [0, 1, 2]:
            raise ValueError('Unaligned drone rows')
        times = [float(row['time']) for row in group]
        if len(set(times)) != 1:
            raise ValueError('Unaligned physical time')
        positions = [[float(row[key]) for key in ['x', 'y', 'z']] for row in group]
        references = [[float(row[key]) for key in ['ref_x', 'ref_y', 'ref_z']] for row in group]
        if not all(math.isfinite(float(value)) for row in group for value in row.values()):
            raise ValueError('Nonfinite trajectory')
        for point, row in zip(positions, group):
            for box in config['boxes']:
                minimum_clearance = min(minimum_clearance, box_distance(point, box))
            maximum_velocity = max(maximum_velocity, math.sqrt(sum(float(row[k])**2 for k in ['vx','vy','vz'])))
            maximum_acceleration = max(maximum_acceleration, math.sqrt(sum(float(row[k])**2 for k in ['ax','ay','az'])))
            maximum_height_error = max(maximum_height_error, abs(point[2]-config['height']))
        for a in range(3):
            for b in range(a+1, 3):
                minimum_separation = min(minimum_separation, math.dist(positions[a], positions[b]))
                squared = sum(((positions[a][axis]-positions[b][axis]) - (references[a][axis]-references[b][axis]))**2 for axis in range(3))
                formation_squared.append(squared)
                if times[0] >= duration*0.95:
                    final_formation_squared.append(squared)
    solver = json.loads((directory/'solver.json').read_text())
    bounds = json.loads((directory/'derivative_bounds.json').read_text())
    times = [float(row['time']) for row in rows[::3]]
    max_step = max(b-a for a,b in zip(times,times[1:]))
    if any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError('Non-increasing trajectory times')
    # Distance-to-obstacle is 1-Lipschitz. Relative speed is at most twice
    # the global single-drone speed bound from polynomial stationary points.
    separation_lower_bound = minimum_separation - bounds['velocity']*max_step
    clearance_lower_bound = minimum_clearance - bounds['velocity']*max_step/2
    metrics = dict(solver, duration=duration, minimum_separation=minimum_separation,
                   minimum_obstacle_clearance=minimum_clearance if config['boxes'] else None,
                   maximum_velocity=maximum_velocity, maximum_acceleration=maximum_acceleration,
                   maximum_height_error=maximum_height_error,
                   velocity_bound=bounds['velocity'], acceleration_bound=bounds['acceleration'],
                   separation_lower_bound=separation_lower_bound,
                   obstacle_clearance_lower_bound=clearance_lower_bound if config['boxes'] else None,
                   formation_rmse=math.sqrt(sum(formation_squared)/len(formation_squared)),
                   final_formation_rmse=math.sqrt(sum(final_formation_squared)/len(final_formation_squared)))
    metrics['trajectory_sha256'] = hashlib.sha256((directory/'trajectory.csv').read_bytes()).hexdigest()
    metrics['scenario_sha256'] = hashlib.sha256((directory/'scenario.json').read_bytes()).hexdigest()
    metrics['source_sha256'] = {str(path.relative_to(ROOT.parent)): hashlib.sha256(path.read_bytes()).hexdigest()
                                for path in [ROOT/'src/formation_planner.cpp', ROOT/'run.py',
                                             ROOT.parent/'src/diff_planner/traj_opt/include/optimizer/poly_traj_utils.hpp',
                                             ROOT.parent/'src/diff_planner/traj_opt/include/optimizer/lbfgs.hpp']}
    endpoint_error = 0.0
    for drone in range(3):
        for row in [rows[drone], rows[-3+drone]]:
            endpoint_error = max(endpoint_error, math.dist(
                [float(row[key]) for key in ['x','y','z']],
                [float(row[key]) for key in ['ref_x','ref_y','ref_z']]))
    metrics['endpoint_error'] = endpoint_error
    metrics['passed'] = (separation_lower_bound >= config['separation']
                         and clearance_lower_bound >= config['radius']
                         and bounds['velocity'] <= config['max_velocity']+1e-6
                         and bounds['acceleration'] <= config['max_acceleration']+1e-6
                         and maximum_height_error < 1e-6
                         and endpoint_error < 1e-6
                         and metrics['formation_rmse'] < 0.2
                         and metrics['final_formation_rmse'] < 0.15)
    (directory/'metrics.json').write_text(json.dumps(metrics, indent=2, allow_nan=False)+'\n')
    draw(config, rows, directory)
    frames = []
    for offset in range(0,len(rows),3):
        group = rows[offset:offset+3]
        frames.append({'time':float(group[0]['time']),
                       'positions':[[float(row[key]) for key in ['x','y','z']] for row in group]})
    data = {'frames':frames,'boxes':config['boxes'],'radius':config['radius'],'metrics':metrics}
    template = (ROOT/'preview_template.html').read_text()
    (directory/'preview.html').write_text(template.replace('__FORMATION_DATA__',json.dumps(data,allow_nan=False)),encoding='utf-8')
    return metrics


def draw(config, rows, directory):
    def xy(x, y):
        return 60+(x+12)*35, 230-y*40
    elements = ['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="480" viewBox="0 0 960 480">',
                '<rect width="960" height="480" fill="white"/>',
                '<text x="30" y="30" font-size="21">Joint NMC / MINCO formation — '+config['name']+'</text>']
    for box in config['boxes']:
        left, top = xy(box[0], box[4])
        elements.append(f'<rect x="{left}" y="{top}" width="{(box[3]-box[0])*35}" height="{(box[4]-box[1])*40}" fill="#cbd5e1"/>')
    colors = ['#2563eb', '#059669', '#d97706']
    for drone in range(3):
        points = ' '.join(f'{x:.3f},{y:.3f}' for row in rows if int(row['drone'])==drone for x,y in [xy(float(row['x']),float(row['y']))])
        elements.append(f'<polyline points="{points}" fill="none" stroke="{colors[drone]}" stroke-width="2"/>')
        elements.append(f'<text x="{100+drone*220}" y="440" fill="{colors[drone]}" font-size="18">UAV {drone+1}</text>')
    elements.append('<text x="30" y="470" font-size="13">Top view. Paths are spatial traces; simultaneous formation is assessed from timestamped CSV.</text></svg>')
    (directory/'paths.svg').write_text('\n'.join(elements))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='narrow', choices=['open','wide','narrow'])
    parser.add_argument('--check-gradient', action='store_true')
    args = parser.parse_args()
    config = json.loads((ROOT/'scenarios'/f'{args.scenario}.json').read_text())
    directory = ROOT/'results'/args.scenario
    generate(config, directory)
    command = [str(ROOT/'build/formation_planner'), str(directory)]
    if args.check_gradient:
        result = subprocess.run(command+['--check-gradient'], check=True, text=True, capture_output=True)
        (directory/'gradient_check.txt').write_text(result.stdout+result.stderr)
        print(result.stdout, end='')
    subprocess.run(command, check=True)
    metrics = validate(config, directory)
    print(json.dumps(metrics, indent=2))
    raise SystemExit(0 if metrics['passed'] else 2)


if __name__ == '__main__':
    main()

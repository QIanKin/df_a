#!/usr/bin/env python3
"""Generate repeatable guides, run the joint C++ optimizer and validate its output."""
import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import struct

from center_search import search
from deformation import schedule
from voxel_map import BoxLookup, ClearanceField, load_cloud

ROOT = Path(__file__).resolve().parent


def smooth_step(value):
    value = min(1.0, max(0.0, value))
    return value**3 * (10 - 15 * value + 6 * value**2)


def center_frame(anchors, x):
    # x increases along the guide. Quintic transitions join horizontal sections
    # with zero slope and curvature, so the heading also varies smoothly.
    index = min(len(anchors)-2, bisect.bisect_right(anchors, [x, math.inf])-1)
    (xa, ya), (xb, yb) = anchors[index:index+2]
    u = (x-xa)/(xb-xa)
    y = ya+(yb-ya)*smooth_step(u)
    slope = (yb-ya)/(xb-xa)*30*u**2*(1-u)**2
    scale = math.hypot(1, slope)
    return y, 1/scale, slope/scale


def height_bounds(config):
    return config.get('height_bounds') or config.get('climb', {}).get('bounds')


def generate(config, directory, manual_center=False, clearance_field=None, manual_deformation=False):
    directory.mkdir(parents=True, exist_ok=True)
    # A failed new run must not retain a previous successful acceptance result.
    for name in ['metrics.json', 'preview.html', 'center_route.json']:
        (directory/name).unlink(missing_ok=True)
    pieces = config['pieces']
    side = config['side_length']
    triangle = [(side/math.sqrt(3), 0), (-side/(2*math.sqrt(3)), side/2),
                (-side/(2*math.sqrt(3)), -side/2)]
    column = [(side, 0), (0, 0), (-side, 0)]
    windows = config.get('deformation_windows', [[-7, -4, 4, 7]] if config.get('deform') else []) if manual_deformation else []
    if any(not (a < b <= c < d) for a, b, c, d in windows):
        raise ValueError('Invalid deformation window')
    use_search = 'center_search' in config and not manual_center
    search_height = use_search and config['center_search'].get('height_step', 0.0)
    climb = None if search_height else config.get('climb')
    if climb:
        start, raised, lower, finish = climb['window']
        low, high = height_bounds(config)
        if not (start < raised <= lower < finish and low < config['height'] < climb['height'] < high):
            raise ValueError('Invalid common climb profile')

    def preset_beta(x):
        return max((smooth_step((x-a)/(b-a))*smooth_step((d-x)/(d-c))
                    for a, b, c, d in windows), default=0.0)

    def formation_frame(center_x, center_y, cos_yaw, sin_yaw, altitude, beta):
        height = config['height'] if altitude is None else altitude
        if altitude is None and climb:
            amount = smooth_step((center_x-start)/(raised-start))*smooth_step((finish-center_x)/(finish-lower))
            height += amount*(climb['height']-height)
        points = []
        for drone in range(3):
            forward = (1-beta)*triangle[drone][0] + beta*column[drone][0]
            lateral = (1-beta)*triangle[drone][1] + beta*column[drone][1]
            points.append([center_x+forward*cos_yaw-lateral*sin_yaw,
                           center_y+forward*sin_yaw+lateral*cos_yaw,
                           height])
        return points

    if use_search:
        # A* proposes a center route with a fixed compact template on
        # deformed scenarios. Only the second stage schedules actual shapes.
        seed_beta = float(bool(config.get('deform')))

        def search_formation(x, y, cos_yaw, sin_yaw, altitude):
            beta = preset_beta(x) if manual_deformation else seed_beta
            return formation_frame(x, y, cos_yaw, sin_yaw, altitude, beta)

        frame, route = search(config, search_formation, box_distance, clearance_field)
        if not manual_deformation:
            route['search_template_beta'] = seed_beta
        start_x, end_x = route['knots'][0][0], route['knots'][-1][0]
    else:
        anchors = config.get('center_anchors', [[-10, 0], [10, 0]])
        if (len(anchors) < 2 or any(len(point) != 2 or not all(map(math.isfinite, point)) for point in anchors)
                or any(b[0] <= a[0] for a, b in zip(anchors, anchors[1:]))):
            raise ValueError('Center anchors need finite x,y and strictly increasing x')

        def frame(x):
            return (*center_frame(anchors, x), None)

        route = {'method': 'manual', 'anchors': anchors}
        start_x, end_x = anchors[0][0], anchors[-1][0]
    xs = [start_x+(end_x-start_x)*node/pieces for node in range(pieces+1)]
    frames = [(x, *frame(x)) for x in xs]

    def positions(node, beta):
        return formation_frame(*frames[node], beta)

    if manual_deformation:
        beta = [preset_beta(x) for x in xs]
        schedule_info = {'method': 'manual_windows'}
    else:
        lookup = BoxLookup(config['boxes'], config['radius']+
                           config.get('deformation_search', {}).get('clearance_margin', 0.06)+0.5) if config['boxes'] else None

        def obstacle_distance(point):
            return lookup(point, box_distance) if lookup is not None else math.inf

        beta, schedule_info = schedule(positions, obstacle_distance, config)

    guides = list(zip(*(positions(node, value) for node, value in enumerate(beta))))
    route['beta'] = beta
    route['deformation'] = schedule_info
    route['samples'] = [[x, y, math.atan2(sin_yaw, cos_yaw)]
                        for x, y, cos_yaw, sin_yaw, _ in frames]
    route['heights'] = [point[2] for point in guides[0]]
    (directory/'center_route.json').write_text(json.dumps(route, indent=2)+'\n')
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


def check_polynomials(directory, rows):
    """Check coefficient ordering and the float32 encoding used by PolyTraj.msg."""
    polynomials = json.loads((directory/'polynomials.json').read_text())['drones']
    if len(polynomials) != 3:
        raise ValueError('Expected three polynomial trajectories')
    def float32(value):
        return struct.unpack('f', struct.pack('f', value))[0]
    boundaries = []
    encoded_boundaries = []
    for polynomial in polynomials:
        if len(polynomial['coefficients']) != 3:
            raise ValueError('Expected three coordinate arrays')
        pieces = len(polynomial['durations'])
        if not pieces or any(len(axis) != 6*pieces for axis in polynomial['coefficients']):
            raise ValueError('Invalid coefficient count')
        if any(not math.isfinite(t) or t<=0 for t in polynomial['durations']):
            raise ValueError('Invalid polynomial duration')
        exact = [0.0]
        encoded = [0.0]
        for duration in polynomial['durations']:
            exact.append(exact[-1]+duration)
            encoded.append(encoded[-1]+float32(duration))
        boundaries.append(exact)
        encoded_boundaries.append(encoded)
    if any(polynomial['durations'] != polynomials[0]['durations'] for polynomial in polynomials):
        raise ValueError('Drone segment times differ')
    maximum_error = maximum_encoded_error = 0.0
    for row in rows:
        drone = int(row['drone'])
        time = float(row['time'])
        polynomial = polynomials[drone]
        for encoded, knots in [(False, boundaries[drone]), (True, encoded_boundaries[drone])]:
            segment = min(len(knots)-2, max(0, bisect.bisect_right(knots, time)-1))
            local_time = min(time, knots[-1])-knots[segment]
            position = []
            for axis in polynomial['coefficients']:
                value = 0.0
                for coefficient in axis[6*segment:6*segment+6]:
                    value = value*local_time+(float32(coefficient) if encoded else coefficient)
                position.append(value)
            error = math.dist(position, [float(row[k]) for k in ['x','y','z']])
            if not math.isfinite(error):
                raise ValueError('Non-finite polynomial position')
            if encoded:
                maximum_encoded_error = max(maximum_encoded_error, error)
            else:
                maximum_error = max(maximum_error, error)
    if maximum_error > 1e-7 or maximum_encoded_error > 1e-3:
        raise ValueError('Polynomial export or ROS float32 encoding changed the trajectory')
    return maximum_error, maximum_encoded_error


def validate(config, directory):
    with (directory/'trajectory.csv').open() as source:
        rows = list(csv.DictReader(source))
    if not rows or len(rows) % 3:
        raise ValueError('Incomplete trajectory export')
    polynomial_error, float32_error = check_polynomials(directory, rows)
    minimum_separation = math.inf
    minimum_clearance = math.inf
    lookup = BoxLookup(config['boxes'],1.0) if 'point_cloud' in config else None
    maximum_velocity = maximum_acceleration = maximum_height_error = 0.0
    minimum_height, maximum_height, maximum_height_difference = math.inf, -math.inf, 0.0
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
        heights = [point[2] for point in positions]
        minimum_height = min(minimum_height, *heights)
        maximum_height = max(maximum_height, *heights)
        maximum_height_difference = max(maximum_height_difference, max(heights)-min(heights))
        for point, row in zip(positions, group):
            if lookup is None:
                for box in config['boxes']:
                    minimum_clearance = min(minimum_clearance, box_distance(point, box))
            else:
                minimum_clearance = min(minimum_clearance,lookup(point,box_distance))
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
    height_ok = maximum_height_error < 1e-6
    altitude_limits = height_bounds(config)
    if altitude_limits:
        low, high = altitude_limits
        between_samples = bounds['velocity']*max_step/2
        height_ok = (minimum_height-between_samples >= low and maximum_height+between_samples <= high
                     and maximum_height_difference < 1e-6)
    metrics = dict(solver, duration=duration, minimum_separation=minimum_separation,
                   minimum_obstacle_clearance=minimum_clearance if config['boxes'] else None,
                   maximum_velocity=maximum_velocity, maximum_acceleration=maximum_acceleration,
                   maximum_height_error=maximum_height_error if not altitude_limits else None,
                   minimum_height=minimum_height, maximum_height=maximum_height,
                   maximum_height_difference=maximum_height_difference,
                   polynomial_export_error=polynomial_error, ros_float32_error=float32_error,
                   velocity_bound=bounds['velocity'], acceleration_bound=bounds['acceleration'],
                   separation_lower_bound=separation_lower_bound,
                   obstacle_clearance_lower_bound=clearance_lower_bound if config['boxes'] else None,
                   formation_rmse=math.sqrt(sum(formation_squared)/len(formation_squared)),
                   final_formation_rmse=math.sqrt(sum(final_formation_squared)/len(final_formation_squared)))
    metrics['trajectory_sha256'] = hashlib.sha256((directory/'trajectory.csv').read_bytes()).hexdigest()
    metrics['scenario_sha256'] = hashlib.sha256((directory/'scenario.json').read_bytes()).hexdigest()
    metrics['polynomials_sha256'] = hashlib.sha256((directory/'polynomials.json').read_bytes()).hexdigest()
    metrics['source_sha256'] = {str(path.relative_to(ROOT.parent)): hashlib.sha256(path.read_bytes()).hexdigest()
                                for path in [ROOT/'src/formation_planner.cpp', ROOT/'run.py', ROOT/'center_search.py', ROOT/'voxel_map.py', ROOT/'deformation.py',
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
                         and height_ok
                         and endpoint_error < 1e-6
                         and metrics['formation_rmse'] < 0.2
                         and metrics['final_formation_rmse'] < 0.15)
    (directory/'metrics.json').write_text(json.dumps(metrics, indent=2, allow_nan=False)+'\n')
    planar_points = [(float(row['x']), float(row['y'])) for row in rows]
    for box in config['boxes']:
        planar_points.extend([(box[0], box[1]), (box[3], box[4])])
    xs, ys = zip(*planar_points)
    extent = (min(xs)-1, min(ys)-1, max(xs)+1, max(ys)+1)
    draw(config, rows, directory, extent)
    frames = []
    for offset in range(0,len(rows),3):
        group = rows[offset:offset+3]
        frames.append({'time':float(group[0]['time']),
                       'positions':[[float(row[key]) for key in ['x','y','z']] for row in group]})
    data = {'frames':frames,'boxes':config['boxes'],'radius':config['radius'],'extent':extent,'metrics':metrics}
    template = (ROOT/'preview_template.html').read_text()
    (directory/'preview.html').write_text(template.replace('__FORMATION_DATA__',json.dumps(data,allow_nan=False)),encoding='utf-8')
    return metrics


def draw(config, rows, directory, extent):
    xmin, ymin, xmax, ymax = extent
    scale = min(840/(xmax-xmin), 360/(ymax-ymin))

    def xy(x, y):
        return 480+(x-(xmin+xmax)/2)*scale, 230-(y-(ymin+ymax)/2)*scale
    elements = ['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="480" viewBox="0 0 960 480">',
                '<rect width="960" height="480" fill="white"/>',
                '<text x="30" y="30" font-size="21">Joint NMC / MINCO formation — '+config['name']+'</text>']
    for box in config['boxes']:
        left, top = xy(box[0], box[4])
        style = 'fill="none" stroke="#6b7c92" stroke-dasharray="5 4"' if box[2] > config['height'] else 'fill="#cbd5e1"'
        elements.append(f'<rect x="{left}" y="{top}" width="{(box[3]-box[0])*scale}" height="{(box[4]-box[1])*scale}" {style}/>')
    colors = ['#2563eb', '#059669', '#d97706']
    for drone in range(3):
        points = ' '.join(f'{x:.3f},{y:.3f}' for row in rows if int(row['drone'])==drone for x,y in [xy(float(row['x']),float(row['y']))])
        elements.append(f'<polyline points="{points}" fill="none" stroke="{colors[drone]}" stroke-width="2"/>')
        elements.append(f'<text x="{100+drone*220}" y="440" fill="{colors[drone]}" font-size="18">UAV {drone+1}</text>')
    elements.append('<text x="30" y="470" font-size="13">Top view. Paths are spatial traces; simultaneous formation is assessed from timestamped CSV.</text></svg>')
    (directory/'paths.svg').write_text('\n'.join(elements))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='narrow', choices=sorted(path.stem for path in (ROOT/'scenarios').glob('*.json')))
    parser.add_argument('--manual-center', action='store_true', help='Use the manual reference route for comparison')
    parser.add_argument('--manual-deformation', action='store_true', help='Use the preset deformation windows for comparison')
    parser.add_argument('--check-gradient', action='store_true')
    parser.add_argument('--planner', type=Path, default=ROOT/'build/formation_planner')
    args = parser.parse_args()
    config = json.loads((ROOT/'scenarios'/f'{args.scenario}.json').read_text())
    name = args.scenario + ('_manual' if args.manual_center else '')
    directory = ROOT/'results'/(name if args.manual_deformation else name+'_auto')
    clearance_field = None
    if 'point_cloud' in config:
        columns = load_cloud(config, ROOT)
        if config['radius']+0.05 > 0.55:
            raise ValueError('Point-cloud search radius exceeds the clearance field')
        clearance_field = ClearanceField(columns, config['point_cloud']['voxel_size'], 0.55)
    generate(config, directory, args.manual_center, clearance_field, args.manual_deformation)
    command = [str(args.planner.resolve()), str(directory)]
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

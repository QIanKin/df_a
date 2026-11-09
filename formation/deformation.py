"""Select formation offsets along a fixed center route."""

import math
import time


def edge_is_safe(start, end, clearance, obstacle_distance, separation):
    # The backend interpolates its reference positions along these same chords.
    for first in range(len(start)):
        for second in range(first):
            relative = tuple(a-b for a, b in zip(start[first], start[second]))
            final = tuple(a-b for a, b in zip(end[first], end[second]))
            delta = tuple(b-a for a, b in zip(relative, final))
            squared_length = sum(d*d for d in delta)
            progress = 0.0
            if squared_length:
                progress = max(0.0, min(1.0, -sum(r*d for r, d in zip(relative, delta))/squared_length))
            if math.sqrt(sum((r+progress*d)**2 for r, d in zip(relative, delta))) < separation:
                return False

    for a, b in zip(start, end):
        intervals = [(a, b, math.dist(a, b)/2)]
        while intervals:
            left, right, half_length = intervals.pop()
            middle = tuple((x+y)/2 for x, y in zip(left, right))
            gap = obstacle_distance(middle)
            if gap >= clearance+half_length:
                continue
            # Distance to occupied space is 1-Lipschitz. Reject if this
            # interval cannot be certified at the chosen spatial tolerance.
            if gap < clearance or half_length <= 0.005:
                return False
            intervals.extend(((left, middle, half_length/2), (middle, right, half_length/2)))
    return True


def schedule(positions, obstacle_distance, config):
    started = time.perf_counter()
    options = config.get('deformation_search', {})
    divisions = options.get('divisions', 10)
    max_step = options.get('max_step', 0.3)
    margin = options.get('clearance_margin', 0.06)
    shape_weight = options.get('shape_weight', 1.0)
    switch_weight = options.get('switch_weight', 2.0)
    if (type(divisions) is not int or divisions < 1
            or not all(math.isfinite(value) for value in (max_step, margin, shape_weight, switch_weight))
            or not 1/divisions <= max_step <= 1 or min(margin, shape_weight, switch_weight) < 0):
        raise ValueError('Invalid deformation search settings')
    clearance = config['radius']+margin
    separation = config['separation']+margin
    levels = [index/divisions for index in range(divisions+1)]

    def candidates(node, indices):
        result = {}
        for index in indices:
            points = positions(node, levels[index])
            if (all(obstacle_distance(point) >= clearance for point in points)
                    and all(math.dist(a, b) >= separation
                            for i, a in enumerate(points) for b in points[:i])):
                result[index] = points
        return result

    previous = candidates(0, [0])
    if not previous:
        raise RuntimeError('The initial triangle has insufficient clearance or separation')
    costs = {0: 0.0}
    parents = []
    transitions_checked = 0
    for node in range(1, config['pieces']+1):
        last = node == config['pieces']
        current = candidates(node, [0] if last else range(len(levels)))
        next_costs, parent = {}, {}
        for index, end in current.items():
            choices = []
            for prior, cost in costs.items():
                change = levels[index]-levels[prior]
                if abs(change) <= max_step+1e-12:
                    choices.append((cost+shape_weight*levels[index]+switch_weight*change**2, prior))
            for cost, prior in sorted(choices):
                transitions_checked += 1
                if edge_is_safe(previous[prior], end, clearance, obstacle_distance, separation):
                    next_costs[index], parent[index] = cost, prior
                    break
        if not next_costs:
            raise RuntimeError(f'No safe deformation transition to waypoint {node} on the fixed center route')
        costs, previous = next_costs, current
        parents.append(parent)

    index = 0
    beta = [levels[index]]
    for parent in reversed(parents):
        index = parent[index]
        beta.append(levels[index])
    return list(reversed(beta)), dict(method='dynamic_programming', divisions=divisions, max_step=max_step,
                                    clearance_margin=margin, shape_weight=shape_weight,
                                    switch_weight=switch_weight, cost=costs[0],
                                    transitions_checked=transitions_checked,
                                    seconds=time.perf_counter()-started)

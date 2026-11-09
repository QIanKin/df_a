"""A* on a forward-moving planar lattice with continuous heading."""

import bisect
import heapq
import math
import time


def edge_frame(y, slope, next_slope, dx, progress):
    dy_dx = slope+(next_slope-slope)*progress
    heading_scale = math.hypot(1, dy_dx)
    return (y+dx*progress*(slope+dy_dx)/2, 1/heading_scale, dy_dx/heading_scale)


def search(config, formation_frame, box_distance):
    started = time.perf_counter()
    options = config['center_search']
    start_x, start_y = options['start']
    goal_x, goal_y = options['goal']
    ymin, ymax = options['y_bounds']
    dx, dy, dslope = 0.5, 0.0625, 0.25
    columns = round((goal_x-start_x)/dx)
    goal_row = round((goal_y-start_y)/dy)
    if (columns < 1 or not math.isclose(start_x+columns*dx, goal_x)
            or not math.isclose(start_y+goal_row*dy, goal_y, abs_tol=1e-9)
            or not ymin <= start_y <= ymax or not ymin <= goal_y <= ymax):
        raise ValueError('A* endpoints must fit the forward lattice and search bounds')

    obstacles = config['boxes']
    clearance = config['radius']+0.05
    start, goal = (0, 0, 0), (columns, goal_row, 0)
    queue = [(math.hypot(goal_x-start_x, goal_y-start_y), 0.0, start)]
    costs, parents = {start: 0.0}, {}
    expanded = 0
    while queue:
        _, cost, state = heapq.heappop(queue)
        if cost != costs[state]:
            continue
        if state == goal:
            break
        column, row, heading = state
        if column == columns:
            continue
        expanded += 1
        x, y = start_x+dx*column, start_y+dy*row
        for next_heading in range(max(-6, heading-2), min(6, heading+2)+1):
            # Integrating a linear slope over dx gives an integer row change.
            next_row = row+heading+next_heading
            next_state = (column+1, next_row, next_heading)
            next_y = start_y+dy*next_row
            if column+1 == columns and next_state != goal:
                continue
            if not ymin <= next_y <= ymax:
                continue
            slope, next_slope = dslope*heading, dslope*next_heading
            next_cost = cost+math.hypot(dx, next_y-y)+0.32*(next_slope-slope)**2
            if next_cost >= costs.get(next_state, math.inf):
                continue
            gap = math.inf
            for u in (0.0, 0.25, 0.5, 0.75, 1.0):
                sample_x = x+u*dx
                sample_y, cos_yaw, sin_yaw = edge_frame(y, slope, next_slope, dx, u)
                if not ymin <= sample_y <= ymax:
                    gap = -math.inf
                    break
                drones = formation_frame(sample_x, sample_y, cos_yaw, sin_yaw)
                center = (sample_x, sample_y, drones[0][2])
                for point in [center, *drones]:
                    for box in obstacles:
                        gap = min(gap, box_distance(point, box))
                if gap < clearance:
                    break
            if gap < clearance:
                continue
            next_cost += dx*2.0*max(0, 0.55-gap)**2
            if next_cost < costs.get(next_state, math.inf):
                costs[next_state], parents[next_state] = next_cost, state
                remaining = math.hypot(goal_x-(x+dx), goal_y-next_y)
                heapq.heappush(queue, (next_cost+remaining, next_cost, next_state))
    else:
        raise RuntimeError('A* found no center route for the prescribed formation')

    states = [goal]
    while states[-1] != start:
        states.append(parents[states[-1]])
    knots = [(start_x+dx*i, start_y+dy*j, dslope*h) for i,j,h in reversed(states)]
    xs = [knot[0] for knot in knots]

    def frame(x):
        index = min(len(knots)-2, bisect.bisect_right(xs, x)-1)
        xa, ya, slope = knots[index]
        return edge_frame(ya, slope, knots[index+1][2], dx, (x-xa)/dx)

    return frame, {'method': 'astar', 'knots': knots, 'expanded': expanded,
                   'seconds': time.perf_counter()-started}

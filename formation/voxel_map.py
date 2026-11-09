"""Import a recorded cloud as occupied voxel volumes."""

import csv
import gzip
import hashlib
import io
import math
from collections import defaultdict


def load_cloud(config, root):
    cloud = config['point_cloud']
    with gzip.open(root/cloud['file'], 'rb') as stream:
        raw = stream.read()
    if hashlib.sha256(raw).hexdigest() != cloud['sha256']:
        raise ValueError('Point-cloud snapshot does not match the configured SHA256')
    size = cloud['voxel_size']
    if not math.isfinite(size) or size <= 0:
        raise ValueError('Invalid voxel size')
    clearing = cloud.get('clearing')
    if clearing is not None:
        xmin,ymin,xmax,ymax = clearing
        if not all(map(math.isfinite,clearing)) or xmin >= xmax or ymin >= ymax:
            raise ValueError('Invalid point-cloud clearing')
    columns = defaultdict(set)
    count = removed = 0
    for row in csv.DictReader(io.StringIO(raw.decode('utf-8'))):
        x, y, z = (math.floor(float(row[axis])/size) for axis in ('x', 'y', 'z'))
        count += 1
        # Remove complete vertical voxel columns within the clearing.
        if clearing is not None and xmin <= (x+0.5)*size < xmax and ymin <= (y+0.5)*size < ymax:
            removed += 1
            continue
        columns[x, y].add(z)
    if not columns:
        raise ValueError('Point-cloud snapshot is empty')
    boxes = []
    for (x, y), levels in sorted(columns.items()):
        first = last = min(levels)
        for z in sorted(levels)[1:]:
            if z != last+1:
                boxes.append([v*size for v in (x,y,first,x+1,y+1,last+1)])
                first = z
            last = z
        boxes.append([v*size for v in (x,y,first,x+1,y+1,last+1)])
    config['boxes'] = [*config['boxes'], *boxes]
    config['point_cloud'].update(points=count, voxels=sum(map(len, columns.values())),
                                 voxel_boxes=len(boxes))
    if clearing is not None:
        cloud['removed_points'] = removed
    return columns


class ClearanceField:
    """Conservative continuous queries over exact capped grid-center distances."""

    def __init__(self, columns, size, limit):
        import numpy as np

        # Compute the distance to voxel volumes, not to their centers.
        cap = limit+size*math.sqrt(3)/2+1e-5
        reach = math.ceil(cap/size+0.5)
        xs, ys = zip(*columns)
        zs = [z for levels in columns.values() for z in levels]
        self.origin = ox,oy,oz = tuple(min(axis)-reach for axis in (xs,ys,zs))
        self.shape = shape = tuple(max(axis)-start+reach+1 for axis,start in zip((xs,ys,zs),self.origin))
        field = np.full(shape, cap*cap, dtype=np.float32)
        for (x,y), levels in columns.items():
            field[x-ox,y-oy,[z-oz for z in levels]] = 0
        for axis in range(3):
            source = np.moveaxis(field,axis,0)
            output = source.copy()
            for delta in range(1,reach+1):
                if delta >= len(source):
                    break
                cost = ((delta-0.5)*size)**2
                np.minimum(output[delta:], source[:-delta]+cost, out=output[delta:])
                np.minimum(output[:-delta], source[delta:]+cost, out=output[:-delta])
            field = np.moveaxis(output,0,axis)
        np.sqrt(field,out=field)
        self.values = memoryview(np.ascontiguousarray(field).reshape(-1))
        self.size, self.limit = size, limit

    def __call__(self, point):
        x,y,z = point
        size = self.size
        i,j,k = math.floor(x/size),math.floor(y/size),math.floor(z/size)
        ox,oy,oz = self.origin
        a,b,c = i-ox,j-oy,k-oz
        nx,ny,nz = self.shape
        if 0 <= a < nx and 0 <= b < ny and 0 <= c < nz:
            dx,dy,dz = x-(i+0.5)*size,y-(j+0.5)*size,z-(k+0.5)*size
            distance = self.values[(a*ny+b)*nz+c]-math.sqrt(dx*dx+dy*dy+dz*dz)-1e-6
            return min(self.limit,distance)
        return self.limit


class BoxLookup:
    """Exact box distances within a local cutoff, using expanded spatial bins."""

    def __init__(self, boxes, limit):
        self.limit = limit
        self.bins = defaultdict(list)
        for box in boxes:
            x0,y0,z0,x1,y1,z1 = box
            for i in range(math.floor(x0-limit),math.floor(x1+limit)+1):
                for j in range(math.floor(y0-limit),math.floor(y1+limit)+1):
                    self.bins[i,j].append(box)

    def __call__(self, point, distance):
        x,y,_ = point
        gap = self.limit
        for box in self.bins.get((math.floor(x),math.floor(y)),()):
            padding = max(0.0,gap)
            if box[0]-padding <= x <= box[3]+padding and box[1]-padding <= y <= box[4]+padding:
                gap = min(gap,distance(point,box))
        return gap


def voxel_marker_groups(boxes):
    groups = defaultdict(list)
    for box in boxes:
        size = tuple(round(box[i+3]-box[i],8) for i in range(3))
        groups[size].append(tuple((box[i]+box[i+3])/2 for i in range(3)))
    return groups.items()

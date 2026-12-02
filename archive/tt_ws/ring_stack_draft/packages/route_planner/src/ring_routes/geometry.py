"""Sparse straight-line ring route; no spline across the aperture."""
import math


def waypoints(center, yaw, before, after, landing):
    if before <= 0 or after <= 0:
        raise ValueError('Ring offsets must be positive')
    x, y, z = center
    nx, ny = math.cos(yaw), math.sin(yaw)
    return [(x-before*nx, y-before*ny, z, yaw), (x,y,z,yaw),
            (x+after*nx, y+after*ny, z, yaw), tuple(landing)]


def sample_route(points, spacing):
    if spacing <= 0:
        raise ValueError('Path spacing must be positive')
    result = [points[0]]
    for start, end in zip(points, points[1:]):
        steps = max(1, int(math.ceil(math.dist(start[:3], end[:3]) / spacing)))
        for step in range(1, steps + 1):
            ratio = step / steps
            xyz = tuple(start[i] + ratio * (end[i]-start[i]) for i in range(3))
            # Yaw is interpolated on the shortest angular arc.
            delta = (end[3]-start[3]+math.pi) % (2*math.pi)-math.pi
            result.append(xyz + (start[3]+ratio*delta,))
    return result


def inside(point, bounds):
    return all(low <= value <= high for value, low, high in
               zip(point[:3], bounds['min_xyz_m'], bounds['max_xyz_m']))

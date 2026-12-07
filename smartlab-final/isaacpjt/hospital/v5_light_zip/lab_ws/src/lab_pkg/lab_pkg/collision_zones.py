import copy
import json
import math

from lab_pkg.nav_safety import valid_footprint


def build_collision_monitor(footprint, padding, settings):
    if not valid_footprint(footprint):
        raise ValueError('Invalid collision monitor footprint')
    p = json.loads(footprint) if isinstance(footprint, str) else footprint
    padding = float(padding)
    g = settings['zone_geometry']
    if not all(math.isfinite(float(v)) and float(v) >= 0 for v in [padding, *g.values()]):
        raise ValueError('Invalid collision monitor margins')
    threshold = float(g['low_speed_threshold'])
    if not 0.01 < threshold < 0.30:
        raise ValueError('low_speed_threshold must be between 0.01 and 0.30 m/s')
    x, y = zip(*p)
    lo, hi, left, right = min(x)-padding, max(x)+padding, max(y)+padding, min(y)-padding
    def rect(front=0., rear=0., side=0.):
        return json.dumps([[hi+front,left+side],[hi+front,right-side],
                           [lo-rear,right-side],[lo-rear,left+side]])
    cfg = copy.deepcopy(settings['collision_monitor'])
    c = cfg['ros__parameters']
    def sub(zone, name, points, vmin, vmax):
        zone[name] = dict(points=points, linear_min=vmin, linear_max=vmax,
                          theta_min=-10., theta_max=10.)
    for name in ('StopZone', 'SlowZone'):
        zone = c[name]
        stop = name == 'StopZone'
        side = float(g['stop_side' if stop else 'slow_side'])
        side_fast = float(g['stop_side_fast' if stop else 'slow_side_fast'])
        f = float(g['stop_forward' if stop else 'slow_forward'])
        r = float(g['stop_reverse' if stop else 'slow_reverse'])
        fl = float(g['stop_forward_low']) if stop else f
        rl = float(g['stop_reverse_low']) if stop else r
        zone['velocity_polygons'] = ['forward_fast','reverse_fast','forward_low','reverse_low','fallback']
        sub(zone, 'forward_fast', rect(front=f,side=side_fast), threshold, 10.)
        sub(zone, 'reverse_fast', rect(rear=r,side=side_fast), -10., -threshold)
        sub(zone, 'forward_low', rect(front=fl,side=side), .001, threshold)
        sub(zone, 'reverse_low', rect(rear=rl,side=side), -threshold, -.001)
        sub(zone, 'fallback', rect(side=side), -10., 10.)
    c['FootprintApproach']['points'] = rect()
    return {"collision_monitor": cfg}



import json
import math


def nominal_footprint(dx=.234, dy=0.):
    x0, x1 = min(-.595, -.361-dx), max(.127, .361-dx)
    y0, y1 = min(-.25, -.25-dy), max(.25, .25-dy)
    return [[x1,y1],[x1,y0],[x0,y0],[x0,y1]]


def valid_footprint(value):
    try:
        p = json.loads(value) if isinstance(value, str) else value
        if len(p) != 4 or any(len(q)!=2 for q in p):
            return False
        if not all(math.isfinite(float(v)) and abs(float(v)) <= 1.0 for q in p for v in q):
            return False
        x, y = zip(*p)
        return (.45 <= max(x)-min(x) <= 1.15 and .35 <= max(y)-min(y) <= 1.15
                and min(x)<0<max(x) and min(y)<0<max(y)
                and len(set(x))==2 and len(set(y))==2
                and len({tuple(q) for q in p})==4
                and all(p[i][0]==p[(i+1)%4][0] or p[i][1]==p[(i+1)%4][1] for i in range(4)))
    except (TypeError, ValueError, KeyError, OverflowError):
        return False


def merge_calibration(params, calibration, footprint_width=None):
    initial = calibration['amcl']['ros__parameters']['initial_pose']
    goal = calibration['send_goal']['ros__parameters']
    dx, dy = float(goal['base_offset_x']), float(goal.get('base_offset_y',0.))
    if not all(math.isfinite(float(initial[k])) for k in ('x','y','z','yaw')) or not all(math.isfinite(v) and abs(v)<.5 for v in (dx,dy)):
        raise ValueError('Invalid initial pose or base offset; restart Isaac Sim')
    params['amcl']['ros__parameters']['initial_pose'] = initial
    candidates = [nominal_footprint(dx,dy)]
    warnings = []
    for name in ('local_costmap','global_costmap'):
        value = calibration.get(name,{}).get(name,{}).get('ros__parameters',{}).get('footprint')
        if valid_footprint(value):
            candidates.append(json.loads(value) if isinstance(value,str) else value)
        else:
            warnings.append(name + ': invalid or missing calibrated footprint; nominal fallback')
    pts = [q for p in candidates for q in p]
    x,y=zip(*pts)
    footprint=[[max(x),max(y)],[max(x),min(y)],[min(x),min(y)],[min(x),max(y)]]
    if not valid_footprint(footprint):
        raise ValueError('Combined footprint exceeds expected Nova Carter scale')
    if footprint_width is not None:
        width = float(footprint_width)
        if not math.isfinite(width) or not .35 <= width <= 1.15:
            raise ValueError('footprint_width must be 0.35..1.15 metres or auto')
        ymin, ymax = -width / 2 - dy, width / 2 - dy
        footprint = [[max(x),ymax],[max(x),ymin],[min(x),ymin],[min(x),ymax]]
        if not valid_footprint(footprint):
            raise ValueError('Invalid explicit footprint width/base offset')
        warnings.append(f'Explicit measured footprint width={width:.3f} m; verify physical envelope including payload')
    for name in ('local_costmap','global_costmap'):
        params[name][name]['ros__parameters']['footprint']=json.dumps(footprint)
    return params, warnings


def footprint_inflation_radius(footprint, padding, resolution, configured):
    points = json.loads(footprint) if isinstance(footprint, str) else footprint
    if not valid_footprint(points) or padding < 0 or resolution <= 0:
        raise ValueError('Invalid footprint, padding or resolution')
    radius = max(math.hypot(abs(x)+padding, abs(y)+padding) for x, y in points)
    return max(configured, (math.ceil(radius/resolution)+1)*resolution)

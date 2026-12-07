import math
import numpy as np


def geometry_profile(half_width=.25, padding=.02, human_radius=.35,
                     human_margin=.10, resolution=.05, doorway_width=1.5,
                     peak=92, cutoff=5, release_time=.50):
    nums = (half_width, padding, human_radius, human_margin, resolution,
            doorway_width, peak, cutoff, release_time)
    if not all(math.isfinite(v) for v in nums) or not (
            half_width > 0 and padding >= 0 and human_radius > 0 and
            human_margin >= 0 and resolution > 0 and doorway_width > 0 and
            0 < cutoff < peak < 100 and release_time > 0):
        raise ValueError('Invalid social geometry')
    observed = human_radius + human_margin + .06
    k = math.sqrt(2*math.log(peak/cutoff))
    side = observed + 2*resolution
    still = observed + 3*resolution
    front = observed + 4*resolution
    residual = doorway_width - 2*(half_width+padding) - 2*human_radius
    taper = max(resolution, math.floor(max(0.,residual)/2/resolution+1e-9)*resolution)
    nominal = half_width + padding + observed
    return dict(sigma_side=side/k, sigma_rear=side/k, sigma_still=still/k,
                sigma_front=front/k, speed_gain=release_time/k,
                nominal=nominal, taper=taper, outer=nominal+taper,
                route_peak=min(peak,100-3*cutoff))


def route_grid(xs, ys, states, free, gaussian, half_width, padding=.02,
               human_radius=.35, human_margin=.10,
               resolution=.05, doorway_width=1.5, peak=92, cutoff=5,
               release_time=.50):
    profile=geometry_profile(half_width,padding,human_radius,human_margin,
                             resolution,doorway_width,peak,cutoff,release_time)
    cap=profile['route_peak']
    values=np.maximum(0,gaussian).astype(float)*cap/peak
    for state in states:
        distance=np.hypot(xs-state['x'],ys-state['y'])
        a=np.clip((distance-human_radius)/(profile['nominal']-human_radius),0.,1.)
        b=np.clip((distance-profile['nominal'])/profile['taper'],0.,1.)
        cost=cap*(1.-.5*a*a*(3.-2.*a)-.5*b*b*(3.-2.*b))
        values=np.maximum(values,cost)
    return np.where(free,np.rint(values),-1).astype(np.int8)


def odom_packet(stamp, scan_stamp, valid, states, map_pose):
    data = [float(stamp), float(scan_stamp or 0.), float(valid)]
    if not valid:
        return data
    x, y, yaw = map_pose
    c, s = math.cos(yaw), math.sin(yaw)
    for t in states:
        dx, dy = t['x']-x, t['y']-y
        data.extend([c*dx+s*dy, -s*dx+c*dy,
                     c*t['vx']+s*t['vy'], -s*t['vx']+c*t['vy'],
                     float(t['age']), 2. if t['direction']=='STILL' else float(t['direction']=='UNKNOWN')])
    return data

"""Runtime helpers for Isaac Sim 5.1; no changes to Nova Carter sensors or physics.

Run these before physics initialization; only researcher pose and drive targets
are updated during playback. The rail conversion fails closed if the imported
M0609 root joint cannot be identified unambiguously.
"""
import json
import math
import os
from pathlib import Path


def configure_soft_shadows(stage):
    """Only a weak directional key casts shadows; all fill lights remain shadow-free."""
    import carb
    from pxr import UsdLux
    settings = carb.settings.get_settings()
    settings.set_bool('/rtx/shadows/enabled', True)
    settings.set_bool('/rtx/ambientOcclusion/enabled', False)
    key = '/Hospital/Lighting/Key'
    for prim in stage.Traverse():
        if prim.HasAPI(UsdLux.LightAPI):
            enabled = str(prim.GetPath()) == key
            UsdLux.ShadowAPI.Apply(prim).CreateShadowEnableAttr(enabled).Set(enabled)
            attr = prim.GetAttribute('collection:shadowLink:includeRoot')
            if attr:
                attr.Set(enabled)
    print('[lighting] soft shadows: weak key only; AO off', flush=True)


def select_view(stage, viewport, camera_path):
    """Fit the entire 13.5 x 6 m plan even with a non-16:9 viewport."""
    from pxr import UsdGeom
    viewport.camera_path = camera_path
    if camera_path != '/Presentation/Top':
        return
    camera = UsdGeom.Camera(stage.GetPrimAtPath(camera_path))
    # Orthographic aperture is expressed in tenths of a stage unit (metres here).
    # Match the viewport aspect while retaining a minimum 16 x 7.5 m frustum.
    try:
        width, height = viewport.resolution
        aspect = float(width) / float(height)
        if not (0.1 < aspect < 10):
            return
        aperture_w = max(160., 75.*aspect)
        aperture_h = aperture_w/aspect
        camera.GetHorizontalApertureAttr().Set(aperture_w)
        camera.GetVerticalApertureAttr().Set(aperture_h)
    except (AttributeError, TypeError, ValueError, ZeroDivisionError):
        # Authored 160 x 90 aperture is the fallback for standard viewports.
        pass


class PlaybackClock:
    """Count actual physics seconds, independent of timeline time range or render FPS."""
    def __init__(self):
        import omni.physx
        self.elapsed = 0.0
        self.subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(self._tick)

    def _tick(self, dt):
        self.elapsed += max(0.0, float(dt))

    def reset(self):
        self.elapsed = 0.0


def route_pose(route, lengths, total, t):
    v, wait = route['speed'], route['wait']
    travel = total / v
    phase = max(0.0, t) % (2 * travel + 2 * wait)
    forward, moving, endpoint = True, True, None
    if phase < travel:
        d = phase * v
    elif phase < travel + wait:
        d, moving, endpoint = total, False, 1
    elif phase < 2 * travel + wait:
        d, forward = total - (phase - travel - wait) * v, False
    else:
        d, moving, endpoint, forward = 0.0, False, 0, False
    d = min(total, max(0.0, d))
    k = 0
    while k < len(lengths)-1 and d > lengths[k]:
        d -= lengths[k]
        k += 1
    a, b = route['points'][k:k+2]
    u = d / lengths[k]
    x, y = a[0] + (b[0]-a[0])*u, a[1] + (b[1]-a[1])*u
    heading = math.degrees(math.atan2(b[1]-a[1], b[0]-a[0])) + (0 if forward else 180)
    if endpoint is not None and route['face'][endpoint] is not None:
        heading = route['face'][endpoint]
    return x, y, heading-90, moving


RESEARCHER_CLEARANCE = .50
RESEARCHER_MAX_STEP = .10
AMR_PREDICTION_TIME = .10


def segment_hits_vehicle(start, end, pose, bounds, radius):
    x, y, yaw = pose
    c, sn = math.cos(yaw), math.sin(yaw)
    def local(p):
        dx, dy = p[0]-x, p[1]-y
        return c*dx+sn*dy, -sn*dx+c*dy
    a, b = local(start), local(end)
    xmin, ymin, xmax, ymax = bounds
    enter, leave = 0., 1.
    for i, (lo, hi) in enumerate(((xmin-radius, xmax+radius),
                                   (ymin-radius, ymax+radius))):
        d = b[i]-a[i]
        if abs(d) < 1e-12:
            if not lo <= a[i] <= hi:
                return False
            continue
        t0, t1 = sorted(((lo-a[i])/d, (hi-a[i])/d))
        enter, leave = max(enter, t0), min(leave, t1)
        if enter > leave:
            return False
    return True

def distance_to_vehicle(point, pose, bounds):
    x, y, yaw = pose
    c, sn = math.cos(yaw), math.sin(yaw)
    dx, dy = point[0]-x, point[1]-y
    lx, ly = c*dx+sn*dy, -sn*dx+c*dy
    xmin, ymin, xmax, ymax = bounds
    return math.hypot(max(xmin-lx, 0., lx-xmax), max(ymin-ly, 0., ly-ymax))

def advance_researcher(route, lengths, total, phase, dt, amr_pose, bounds,
                       radius, motion_padding=0.):
    dt = min(RESEARCHER_MAX_STEP, max(0., dt))
    candidate = phase + dt
    old = route_pose(route, lengths, total, phase)
    new = route_pose(route, lengths, total, candidate)
    if math.dist(old[:2], new[:2]) < 1e-10:
        return candidate, False
    if amr_pose is None:
        return phase, True
    if segment_hits_vehicle(old[:2], new[:2], amr_pose,
            bounds, radius + RESEARCHER_CLEARANCE + motion_padding):
        before = distance_to_vehicle(old[:2], amr_pose, bounds)
        after = distance_to_vehicle(new[:2], amr_pose, bounds)
        if after < before - 1e-9 or after <= 1e-9:
            return phase, True
    return candidate, False


class Researchers:
    def __init__(self, stage, amr_chassis=None, amr_bounds=None):
        self.stage = stage
        self.amr_path = str(amr_chassis.GetPath()) if amr_chassis is not None else None
        self.amr_bounds = tuple(float(v) for v in amr_bounds) if amr_bounds is not None else None
        if self.amr_path and (self.amr_bounds is None or len(self.amr_bounds) != 4
                or not all(math.isfinite(v) for v in self.amr_bounds)
                or self.amr_bounds[0] >= self.amr_bounds[2]
                or self.amr_bounds[1] >= self.amr_bounds[3]):
            raise ValueError('Invalid AMR physical bounds')
        self.radii = {}
        self.routes = json.loads(Path(__file__).with_name('researcher_routes.json').read_text())
        self.log_enabled = os.environ.get("HOSPITAL_RESEARCHER_LOGS") == "1"
        self.random_mode = os.environ.get('HOSPITAL_RESEARCHER_MODE', 'random') == 'random'
        self.random_walk = None
        self.data = []
        self.sim_view = None
        self.views = None
        self.last_time = None
        self.last_warning = None
        self.last_retry = -1.0
        self.last_log = -1.0
        for name, route in self.routes.items():
            path = '/Hospital/Researchers/' + name
            p = stage.GetPrimAtPath(path)
            collider = stage.GetPrimAtPath(path + '_Collision')
            if not p or not collider:
                raise RuntimeError(f'Researcher visual/collider missing: {name}; apply both V5 files')
            pts = route['points']
            lengths = [math.dist(a,b) for a,b in zip(pts,pts[1:])]
            self.data.append((p,collider,route,lengths,sum(lengths)))
            if self.amr_path:
                body = collider.GetChild('BodyCollider')
                scale = body.GetAttribute('xformOp:scale').Get()
                size = float(body.GetAttribute('size').Get())
                self.radii[name] = .5 * size * math.hypot(float(scale[0]), float(scale[1]))
        self.reset()
        self._log(f'[researchers V5] {len(self.data)} independent visual + collision bodies', flush=True)

    def _connect_physics(self):
        import omni.physics.tensors as tensors
        sim_view = tensors.create_simulation_view('numpy')
        sim_view.set_subspace_roots('/')
        views = {}
        for _, collider, _, _, _ in self.data:
            path = str(collider.GetPath())
            view = sim_view.create_rigid_body_view(path)
            if view.count != 1:
                raise RuntimeError(f'Expected one kinematic actor at {path}, got {view.count}')
            views[path] = view
        if self.amr_path:
            amr_view = sim_view.create_rigid_body_view(self.amr_path)
            if amr_view.count != 1:
                raise RuntimeError(f'Expected one AMR chassis actor at {self.amr_path}')
            self.amr_view = amr_view
        self.sim_view, self.views = sim_view, views
        self.last_warning = None
        self._log('[researchers V5] collision tensor views connected', flush=True)

    def reset(self):
        self.views = self.sim_view = self.amr_view = None
        self.phases = {str(p.GetName()): 0. for p, *_ in self.data}
        self.blocked = {name: False for name in self.phases}
        self.previous_amr = None
        if self.random_mode:
            from researcher_random import RandomResearchers
            config = json.loads(Path(__file__).with_name('researcher_random.json').read_text())
            seed = os.environ.get('HOSPITAL_RESEARCHER_SEED')
            self.random_walk = RandomResearchers(self.routes, config, seed=seed)
            self._log(f'[researchers] random cardinal motion; {self.random_walk.min_wait:g}-{self.random_walk.max_wait:g}s simulation-time stops; run seed={self.random_walk.seed}', flush=True)
        self.last_time = None
        self.last_retry = self.last_log = -1.0
        self.last_warning = None
        self._apply(0.0, physics=False)

    @staticmethod
    def _usd_pose(prim, x, y, yaw):
        from pxr import Gf
        prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(x,y,0))
        prim.GetAttribute('xformOp:rotateZ').Set(float(yaw))

    def _log(self, message, *, flush=False):
        if self.log_enabled:
            print(message, flush=flush)

    def _warn(self, exc):
        msg = str(exc)
        if msg != self.last_warning:
            policy = ('route motion held when physics is unavailable' if self.amr_path
                      else 'visual motion continues, USD collision fallback is unverified')
            self._log(f'[researchers] WARNING: {policy}: {msg}', flush=True)
            self.last_warning = msg

    def _apply(self, t, physics):
        import numpy as np
        log_now = self.log_enabled and physics and t >= self.last_log + 2.0
        for p,c,r,lengths,total in self.data:
            name = str(p.GetName())
            phase = self.phases[name] if self.amr_path else t
            if self.random_mode:
                walker = self.random_walk.walkers[name]
                x,y,yaw,moving = walker.pose()
                phase = walker.walking_time
            else:
                x,y,yaw,moving = route_pose(r,lengths,total,phase)
            moving = moving and not self.blocked.get(name, False)
            self._usd_pose(p,x,y,yaw)
            swing=23*math.sin(2*math.pi*1.8*phase) if moving else 0.
            for child,value in [('LegL',swing),('LegR',-swing),('ArmL',-swing*.65),('ArmR',swing*.65)]:
                p.GetChild(child).GetAttribute('xformOp:rotateX').Set(float(value))
            actual = None
            if physics and self.views:
                try:
                    h = math.radians(yaw) / 2
                    target = np.array([[x,y,0.,0.,0.,math.sin(h),math.cos(h)]],dtype=np.float32)
                    indices = np.array([0],dtype=np.int32)
                    view = self.views[str(c.GetPath())]
                    view.set_transforms(target, indices)
                    view.set_kinematic_targets(target, indices)
                    if log_now:
                        actual = view.get_transforms()[0,:2]
                        if math.dist(actual, (x,y)) > .05:
                            self._warn(f'{c.GetPath()} physics readback differs by > 5 cm')
                except Exception as exc:
                    self._warn(exc)
                    self.views = self.sim_view = None
                    self.last_retry = t
                    self._usd_pose(c,x,y,yaw)
            else:
                self._usd_pose(c,x,y,yaw)
            if log_now:
                collider_text = 'unverified' if actual is None else f'({actual[0]:.3f}, {actual[1]:.3f})'
                self._log(f'[researchers V5] {p.GetName()} t={t:.2f}s visual=({x:.3f}, {y:.3f}) collider={collider_text}', flush=True)
        if log_now:
            self.last_log = t

    def step(self, t):
        if t <= 0 or t == self.last_time:
            return
        if self.views is None and (self.last_retry < 0 or t-self.last_retry >= 1.0):
            self.last_retry = t
            try:
                self._connect_physics()
            except Exception as exc:
                self.views = self.sim_view = None
                self._warn(exc)
        dt = max(0., t-(self.last_time if self.last_time is not None else 0.))
        pose = None
        motion_padding = 0.
        if self.amr_path:
            if self.views is not None:
                try:
                    values = self.amr_view.get_transforms()[0]
                    x,y,z,qx,qy,qz,qw = map(float, values)
                    if not all(math.isfinite(v) for v in values):
                        raise ValueError('Nonfinite AMR transform')
                    norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
                    if norm < .5:
                        raise ValueError('Invalid AMR quaternion')
                    qx,qy,qz,qw = (v/norm for v in (qx,qy,qz,qw))
                    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
                    pose = (x,y,yaw)
                    if self.previous_amr is not None and dt > 0:
                        prev = self.previous_amr
                        delta_yaw = math.atan2(math.sin(yaw-prev[2]), math.cos(yaw-prev[2]))
                        xmin,ymin,xmax,ymax = self.amr_bounds
                        corner = math.hypot(max(abs(xmin),abs(xmax)), max(abs(ymin),abs(ymax)))
                        motion_padding = (math.dist(pose[:2],prev[:2])+corner*abs(delta_yaw)) * AMR_PREDICTION_TIME/dt
                except Exception as exc:
                    self._warn(exc)
                    self.views = self.sim_view = self.amr_view = None
                    self.last_retry = t
                    pose = None
            self.previous_amr = pose
        if self.random_mode:
            def allowed(name, start, end):
                if not self.amr_path:
                    return True
                if pose is None:
                    return False
                radius = self.radii[name] + RESEARCHER_CLEARANCE + motion_padding
                if not segment_hits_vehicle(start, end, pose, self.amr_bounds, radius):
                    return True
                before = distance_to_vehicle(start, pose, self.amr_bounds)
                after = distance_to_vehicle(end, pose, self.amr_bounds)
                return after >= before - 1e-9 and after > 1e-9
            if dt > RESEARCHER_MAX_STEP:
                self.random_walk.elapse_held_time(dt-RESEARCHER_MAX_STEP)
            self.random_walk.step(min(RESEARCHER_MAX_STEP, dt), allowed, amr_pose=pose)
            for name, walker in self.random_walk.walkers.items():
                if walker.blocked != self.blocked[name]:
                    if walker.blocked:
                        event = ('WAIT: AMR route blocked; heading held' if walker.waiting_for_amr
                                 else 'WAIT: no safe step')
                    else:
                        event = 'RESUME: safe step'
                    self._log(f'[researchers] {name} {event}', flush=True)
                self.blocked[name] = walker.blocked
        elif self.amr_path:
            for p,_,r,lengths,total in self.data:
                name = str(p.GetName())
                old = self.phases[name]
                if pose is None:
                    new, blocked = old, True
                else:
                    new, blocked = advance_researcher(r,lengths,total,old,dt,pose,
                        self.amr_bounds,self.radii[name],motion_padding)
                if blocked != self.blocked[name]:
                    event = 'WAIT: physical AMR path blocked' if blocked else 'RESUME: physical path clear (researcher priority)'
                    self._log(f'[researchers] {name} {event}', flush=True)
                self.phases[name], self.blocked[name] = new, blocked
        self._apply(t, physics=True)
        self.last_time = t


BELT_RADIUS = 0.60
BELT_STRAIGHT = 3.30
BELT_ARC = math.pi * BELT_RADIUS
BELT_LENGTH = 2 * (BELT_STRAIGHT + BELT_ARC)
BELT_STRIP_COUNT = round(BELT_LENGTH / 0.10)
BELT_PATH = '/Hospital/Furniture/Collection/SpecimenConveyor'


def belt_pose(distance):
    """Return x, y and clockwise unit tangent at a center-line distance (m)."""
    s = distance % BELT_LENGTH
    r, length, arc = BELT_RADIUS, BELT_STRAIGHT, BELT_ARC
    if s < length:
        return .4, 1.35 + s, 0., 1.
    s -= length
    if s < arc:
        a = math.pi - s/r
        return 1.+r*math.cos(a), 4.65+r*math.sin(a), math.sin(a), -math.cos(a)
    s -= arc
    if s < length:
        return 1.6, 4.65-s, 0., -1.
    s -= length
    a = -s/r
    return 1.+r*math.cos(a), 1.35+r*math.sin(a), math.sin(a), -math.cos(a)


def belt_strip_points(distance):
    """Non-colliding visual strips, slightly above the physical belt."""
    points = []
    for i in range(BELT_STRIP_COUNT):
        x,y,tx,ty = belt_pose(distance+i*BELT_LENGTH/BELT_STRIP_COUNT)
        nx,ny = -ty,tx
        for u,v in [(-.24,-.005),(-.24,.005),(.24,.005),(.24,-.005)]:
            points.append((x+u*nx+v*tx,y+u*ny+v*ty,.752))
    return points


class ConveyorBelt:
    """Animate only surface markings; existing PhysX belt colliders stay fixed.

    Time is simulation seconds, not wall-clock time. Both launch scripts call
    step only while playing; pause freezes motion and stop/replay resets time.
    """
    def __init__(self, stage):
        self.prim = stage.GetPrimAtPath(BELT_PATH+'/MovingStrips')
        self.speed = float(stage.GetPrimAtPath(BELT_PATH).GetAttribute('hospital:surfaceSpeedMps').Get())
        self.points = self.prim.GetAttribute('points')
        if not self.prim or not self.points:
            raise RuntimeError('Conveyor MovingStrips mesh missing: update USDA and runtime together')
        self.last_time = None
        self.step(0.)
        print(f'[conveyor] clockwise, {self.speed:.2f} m/s; active on Play', flush=True)

    def step(self, t):
        from pxr import Gf, Vt
        t = max(0., float(t))
        if t == self.last_time:
            return
        self.points.Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in belt_strip_points(t*self.speed)]))
        self.last_time = t


def setup_lab_a_rail(stage):
    """Build a world-fixed rail base + prismatic joint to the original base link.

    The arm's existing root fixed joint is converted, preserving six arm joints
    and gripper joints. Must run before World.reset/physics initialization.
    Returns linear DriveAPI or None on unsupported asset structure.
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema
    stand='/Hospital/Furniture/LabA/Stand'
    arm=stage.GetPrimAtPath(stand+'/ArmMount/M0609_2FG14')
    if not arm:
        return None
    # Make references editable where necessary; do not edit external asset.
    for p in list(Usd.PrimRange(arm)):
        if p.IsInstance():
            p.SetInstanceable(False)
    arm=stage.GetPrimAtPath(arm.GetPath())
    fixed=[]
    for p in Usd.PrimRange(arm):
        if not p.IsA(UsdPhysics.FixedJoint):
            continue
        j=UsdPhysics.FixedJoint(p)
        b0,b1=j.GetBody0Rel().GetTargets(),j.GetBody1Rel().GetTargets()
        if bool(b0)==bool(b1):
            continue
        targets=b0 or b1
        if len(targets)==1:
            base=stage.GetPrimAtPath(targets[0])
            if base and base.HasAPI(UsdPhysics.RigidBodyAPI):
                fixed.append((p,base))
    roots=[p for p in Usd.PrimRange(arm) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(fixed)!=1 or len(roots)!=1:
        print(f'[rail] NOT activated: expected one world-fixed joint and one articulation root, got {len(fixed)}/{len(roots)}. Arm stays fixed; inspect M0609 USD.',flush=True)
        return None
    old,base=fixed[0]; root=roots[0]
    if base.IsInstanceProxy() or old.IsInstanceProxy():
        print('[rail] NOT activated: base or joint is an instance proxy.',flush=True); return None
    cache=UsdGeom.XformCache()
    bw=cache.GetLocalToWorldTransform(base)
    pos=bw.ExtractTranslation(); rot=bw.ExtractRotationQuat()
    # Separate rigid support at initial base world pose, with world orientation.
    # Parent Stand is identity in this asset.
    carrier=UsdGeom.Xform.Define(stage,stand+'/RailFixedBase')
    carrier.AddTranslateOp().Set(pos)
    UsdPhysics.RigidBodyAPI.Apply(carrier.GetPrim())
    UsdPhysics.MassAPI.Apply(carrier.GetPrim()).CreateMassAttr(100.)
    anchor=UsdPhysics.FixedJoint.Define(stage,stand+'/RailWorldAnchor')
    anchor.CreateBody1Rel().SetTargets([carrier.GetPath()])
    anchor.CreateLocalPos0Attr().Set(Gf.Vec3f(*pos))
    anchor.CreateLocalPos1Attr().Set(Gf.Vec3f(0))
    anchor.CreateLocalRot0Attr().Set(Gf.Quatf(1))
    anchor.CreateLocalRot1Attr().Set(Gf.Quatf(1))
    # Remove original root marker, put it on the new world-fixed anchor.
    root.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    old.SetActive(False)
    x_travel = stage.GetPrimAtPath(stand).GetAttribute('hospital:railCrossTravelM')
    x_travel = x_travel.Get() if x_travel else 0.
    gantry_attr = stage.GetPrimAtPath(stand).GetAttribute('hospital:overheadGantry')
    gantry = bool(gantry_attr and gantry_attr.Get())
    y_from = carrier.GetPrim()
    y_body = base
    y_rotation = rot
    if x_travel:
        carriage = UsdGeom.Xform.Define(stage, stand + '/RailYCarriage')
        carriage.AddTranslateOp().Set(pos)
        y_body = carriage.GetPrim()
        y_rotation = Gf.Quatd(1.)
        UsdPhysics.RigidBodyAPI.Apply(y_body)
        UsdPhysics.MassAPI.Apply(y_body).CreateMassAttr(20.)

        x_joint = UsdPhysics.PrismaticJoint.Define(stage, stand + '/Rail_X')
        if gantry:
            x_joint.CreateBody0Rel().SetTargets([carrier.GetPath()])
            x_joint.CreateBody1Rel().SetTargets([y_body.GetPath()])
            y_from = y_body
            y_body = base
            y_rotation = rot
        else:
            x_joint.CreateBody0Rel().SetTargets([y_body.GetPath()])
            x_joint.CreateBody1Rel().SetTargets([base.GetPath()])
        x_joint.CreateAxisAttr('X')
        x_joint.CreateLocalPos0Attr(Gf.Vec3f(0))
        x_joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        x_joint.CreateLocalRot0Attr(Gf.Quatf(1))
        inv_x = Gf.Quatd(1.) if gantry else rot.GetInverse()
        x_joint.CreateLocalRot1Attr(Gf.Quatf(float(inv_x.GetReal()), Gf.Vec3f(*inv_x.GetImaginary())))
        x_joint.CreateLowerLimitAttr(-float(x_travel))
        x_joint.CreateUpperLimitAttr(0.)
        x_joint.CreateCollisionEnabledAttr(False)
        cross_drive = UsdPhysics.DriveAPI.Apply(x_joint.GetPrim(), 'linear')
        cross_drive.CreateTypeAttr('force')
        cross_drive.CreateStiffnessAttr(50000.)
        cross_drive.CreateDampingAttr(8000.)
        cross_drive.CreateMaxForceAttr(15000.)
        cross_drive.CreateTargetPositionAttr(0.)
        cross_drive.CreateTargetVelocityAttr(0.)
        PhysxSchema.PhysxJointAPI.Apply(x_joint.GetPrim()).CreateMaxJointVelocityAttr(.10)
        if gantry:
            beam = UsdGeom.Cube.Define(stage, f'{carriage.GetPath()}/MovingBeam')
            beam.CreateSizeAttr(1.)
            beam.AddTranslateOp().Set(Gf.Vec3d(0, 0, .09))
            beam.AddScaleOp().Set(Gf.Vec3f(.16, 2.82, .12))
            beam.CreateDisplayColorAttr([(0.31, 0.39, 0.48)])
            UsdPhysics.CollisionAPI.Apply(beam.GetPrim())
            for name, dy in (('NorthWallShoe', 1.39), ('SouthWallShoe', -1.39)):
                shoe = UsdGeom.Cube.Define(stage, f'{carriage.GetPath()}/{name}')
                shoe.CreateSizeAttr(1.)
                shoe.AddTranslateOp().Set(Gf.Vec3d(0, dy, .09))
                shoe.AddScaleOp().Set(Gf.Vec3f(.24, .18, .16))
                shoe.CreateDisplayColorAttr([(1., .55, .08)])
            track = UsdGeom.Cube.Define(stage, f'{carriage.GetPath()}/MovingYTrack')
            track.CreateSizeAttr(1.)
            track.AddTranslateOp().Set(Gf.Vec3d(0, 0, .025))
            track.AddScaleOp().Set(Gf.Vec3f(.09, 2.68, .025))
            track.CreateDisplayColorAttr([(.16,.67,.88)])
            moving_mount = UsdGeom.Cube.Define(stage, base.GetPath().AppendChild('GantryMount'))
            moving_mount.CreateSizeAttr(1.)
            moving_mount.AddTranslateOp().Set(Gf.Vec3d(0,0,-.027))
            moving_mount.AddScaleOp().Set(Gf.Vec3f(.22,.23,.055))
            moving_mount.CreateDisplayColorAttr([(0.38,0.45,0.52)])
        else:
            for index, dy in enumerate((-.14, .14)):
                guide = UsdGeom.Cube.Define(stage, f'{carriage.GetPath()}/CrossGuide{index}')
                guide.CreateSizeAttr(1.)
                guide.AddTranslateOp().Set(Gf.Vec3d(-float(x_travel)/2, dy, -.030))
                guide.AddScaleOp().Set(Gf.Vec3f(.38+float(x_travel), .022, .025))
                guide.CreateDisplayColorAttr([(0.31, 0.39, 0.48)])
        print(f'[rail] Lab A X axis: {-x_travel:+.3f} to 0 m', flush=True)
    j=UsdPhysics.PrismaticJoint.Define(stage,stand+'/Rail_Y')
    j.CreateBody0Rel().SetTargets([y_from.GetPath()])
    j.CreateBody1Rel().SetTargets([y_body.GetPath()])
    j.CreateAxisAttr('Y')
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(1))
    inv=y_rotation.GetInverse(); j.CreateLocalRot1Attr().Set(Gf.Quatf(float(inv.GetReal()),Gf.Vec3f(*inv.GetImaginary())))
    j.CreateLowerLimitAttr(-.7); j.CreateUpperLimitAttr(.7)
    j.CreateCollisionEnabledAttr(False)
    drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),'linear')
    drive.CreateTypeAttr('force'); drive.CreateStiffnessAttr(50000.); drive.CreateDampingAttr(8000.)
    drive.CreateMaxForceAttr(15000.); drive.CreateTargetPositionAttr(0.); drive.CreateTargetVelocityAttr(0.)
    joint_api=PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    if hasattr(joint_api,'CreateMaxJointVelocityAttr'):
        joint_api.CreateMaxJointVelocityAttr(.2)
    # Visible slide plate is attached to moving arm base (no additional collider).
    plate=stage.GetPrimAtPath(stand+'/BareMountingPlate')
    if plate and not gantry:
        local=cache.GetLocalToWorldTransform(plate)*bw.GetInverse()
        slide=UsdGeom.Cube.Define(stage,base.GetPath().AppendChild('RailMovingPlate'))
        slide.CreateSizeAttr(1.)
        slide.AddTransformOp().Set(local)
        slide.CreateDisplayColorAttr([(0.51,0.55,0.59)])
        plate.SetActive(False)
    if gantry:
        print('[rail] overhead beam moves on X; arm carriage moves on Y', flush=True)
    print('[rail] Lab A prismatic axis authored: /Hospital/Furniture/LabA/Stand/Rail_Y, ±0.7m',flush=True)
    return drive


def demo_rail(drive,t):
    """Optional unloaded test only; use proper arm/worker interlocks in integration."""
    if drive is None: return
    # Smooth triangular target: 0 -> +0.7 -> -0.7 -> 0, 0.2m/s.
    phase=max(0.,t)%14.
    target=.2*phase if phase<3.5 else (.7-.2*(phase-3.5) if phase<10.5 else -.7+.2*(phase-10.5))
    drive.GetTargetPositionAttr().Set(float(target))

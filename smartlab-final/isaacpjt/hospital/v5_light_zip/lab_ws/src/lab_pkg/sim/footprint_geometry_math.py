import numpy as np


def transformed_mesh_bounds(points, matrix):
    p = np.asarray(points, dtype=float)
    m = np.asarray(matrix, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or not len(p) or m.shape != (4, 4):
        raise ValueError('Missing mesh points or invalid transform')
    if not np.isfinite(p).all() or not np.isfinite(m).all():
        raise ValueError('Non-finite geometry')
    xyz = p @ m[:3, :3] + m[3, :3]
    return xyz.min(axis=0), xyz.max(axis=0)


def transformed_primitive_bounds(kind, matrix, *, size=None, radius=None, height=None, axis='Z'):
    m = np.asarray(matrix, dtype=float)
    if m.shape != (4, 4) or not np.isfinite(m).all():
        raise ValueError('Invalid primitive transform')
    a = m[:3, :3]
    center = m[3, :3]
    if kind == 'Cube':
        if not np.isfinite(size) or size <= 0:
            raise ValueError('Invalid cube size')
        half = size / 2 * np.abs(a).sum(axis=0)
    else:
        if not np.isfinite(radius) or radius <= 0:
            raise ValueError('Invalid radius')
        if kind == 'Sphere':
            half = radius * np.linalg.norm(a, axis=0)
        else:
            if axis not in ('X', 'Y', 'Z') or not np.isfinite(height) or height < 0:
                raise ValueError('Invalid axial geometry')
            k = 'XYZ'.index(axis)
            axial = height / 2 * np.abs(a[k])
            if kind == 'Cylinder':
                half = axial + radius * np.linalg.norm(np.delete(a, k, axis=0), axis=0)
            elif kind == 'Capsule':
                half = axial + radius * np.linalg.norm(a, axis=0)
            else:
                raise ValueError('Unsupported primitive')
    return center-half, center+half


def is_nonvisual_path(path):
    segments = str(path).lower().split('/')
    return (any(s in ('collision', 'collisions', 'collider', 'colliders', 'debug', 'visualization')
                for s in segments) or any('frustum' in s or 'pointcloud' in s for s in segments))


def envelope(bounds):
    if not bounds:
        raise ValueError('No usable geometry')
    a = np.asarray(bounds, dtype=float)
    if a.ndim != 3 or a.shape[1:] != (2, 3) or not np.isfinite(a).all() or np.any(a[:,0] > a[:,1]):
        raise ValueError('Invalid geometry bounds')
    return a[:,0].min(axis=0), a[:,1].max(axis=0)

"""Shared by sim_bag_to_gt and sim_vio_compare: config, pose maths, TUM files.

Poses are 4x4 numpy matrices T_a_b (a point in b -> a). Quaternions are (x, y, z, w) as in
TUM files and ROS messages.
"""

import os

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

PACKAGE = 'px4_offboard_tests'


def resolve_config(value):
    """A bare file name is in this package's config folder; anything else is a path."""
    path = os.path.expanduser(str(value))
    if os.sep not in path:
        path = os.path.join(get_package_share_directory(PACKAGE), 'config', path)
    if not os.path.isfile(path):
        raise SystemExit(f'config not found: {path}')
    return os.path.abspath(path)


class Config:
    """A YAML file in which every key is required; a missing key stops with its name."""

    def __init__(self, path):
        self.path = path
        with open(path, encoding='utf-8') as f:
            self.raw = yaml.safe_load(f) or {}

    def get(self, dotted):
        node = self.raw
        for key in dotted.split('.'):
            if not isinstance(node, dict) or key not in node:
                raise SystemExit(f'{self.path}: missing key "{dotted}"')
            node = node[key]
        return node

    def number(self, dotted):
        value = self.get(dotted)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise SystemExit(f'{self.path}: "{dotted}" must be a number, got {value!r}')
        return float(value)

    def flag(self, dotted):
        value = self.get(dotted)
        if not isinstance(value, bool):
            raise SystemExit(f'{self.path}: "{dotted}" must be true or false, got {value!r}')
        return value


def bag_path(cfg):
    path = os.path.abspath(os.path.expanduser(str(cfg.get('bag')))).rstrip('/')
    if not os.path.isfile(os.path.join(path, 'metadata.yaml')):
        raise SystemExit(f'{cfg.path}: bag {path} is not a ROS 2 bag folder (no metadata.yaml)')
    return path


def gt_dir(cfg):
    return bag_path(cfg) + str(cfg.get('convert.out_suffix'))


# --- rotations and poses ----------------------------------------------------------------------

def quat_matrix(q):
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_quat(R):
    """(x, y, z, w) of a rotation matrix, w >= 0."""
    m = np.asarray(R, dtype=float)
    t = np.trace(m)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
        q[i] = s / 4
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
    q = np.array(q)
    return q if q[3] >= 0 else -q


def pose(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_matrix(q)
    T[:3, 3] = p
    return T


def inverse(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


def rot_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def transform_msg(t):
    """4x4 of a geometry_msgs/Transform."""
    return pose((t.translation.x, t.translation.y, t.translation.z),
                (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))


# --- TUM files ---------------------------------------------------------------------------------

def write_tum(path, stamps_s, poses, header):
    with open(path, 'w', encoding='utf-8') as f:
        for line in header:
            f.write(f'# {line}\n')
        f.write('# timestamp x y z qx qy qz qw\n')
        for t, T in zip(stamps_s, poses):
            q = matrix_quat(T[:3, :3])
            f.write(f'{t:.9f} {T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f} '
                    f'{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n')


def read_tum(path):
    """(stamps (N,), poses (N, 4, 4)), sorted by time, duplicate stamps dropped."""
    data = np.loadtxt(path, comments='#', ndmin=2)
    if data.shape[1] != 8 or len(data) == 0:
        raise SystemExit(f'{path}: not a TUM file (t x y z qx qy qz qw)')
    data = data[np.argsort(data[:, 0], kind='stable')]
    keep = np.concatenate([[True], np.diff(data[:, 0]) > 0])
    data = data[keep]
    return data[:, 0], np.array([pose(r[1:4], r[4:8]) for r in data])


def interpolate(stamps, poses, query, max_gap_s):
    """Poses at `query` times: position linear, rotation slerp, between the neighbouring samples.
    Returns (mask of the query times that have samples within max_gap_s on both sides, poses)."""
    query = np.asarray(query, dtype=float)
    i = np.searchsorted(stamps, query)
    ok = (i > 0) & (i < len(stamps))
    i1 = np.clip(i, 1, len(stamps) - 1)
    i0 = i1 - 1
    exact = np.isclose(stamps[np.clip(i, 0, len(stamps) - 1)], query, rtol=0, atol=1e-9)
    ok |= exact
    gap = np.maximum(query - stamps[i0], stamps[i1] - query)
    ok &= (gap <= max_gap_s) | exact
    out = np.repeat(np.eye(4)[None], len(query), axis=0)
    for n in np.nonzero(ok)[0]:
        a, b = i0[n], i1[n]
        if exact[n]:
            out[n] = poses[np.clip(i[n], 0, len(stamps) - 1)]
            continue
        u = (query[n] - stamps[a]) / (stamps[b] - stamps[a])
        out[n, :3, 3] = (1 - u) * poses[a, :3, 3] + u * poses[b, :3, 3]
        out[n, :3, :3] = quat_matrix(slerp(matrix_quat(poses[a, :3, :3]), matrix_quat(poses[b, :3, :3]), u))
    return ok, out


def slerp(q0, q1, u):
    q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + u * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1 - u) * th) * q0 + np.sin(u * th) * q1) / np.sin(th)


def fit_rigid(src, dst, scale=False):
    """Umeyama: (R, t, s) minimising |dst - (s R src + t)|, for (N, 3) point sets."""
    mu_s, mu_d = src.mean(axis=0), dst.mean(axis=0)
    a, b = src - mu_s, dst - mu_d
    U, S, Vt = np.linalg.svd(b.T @ a / len(src))
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / (a ** 2).sum(axis=1).mean()) if scale else 1.0
    return R, mu_d - s * R @ mu_s, s

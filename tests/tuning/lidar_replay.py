"""Recorded Mid-360 returns, matching the MuJoCo viewer replay convention.

Matches mujoco_ros2_control: firing-time poses, robot-hit rejection, heading crop,
first-return voxel selection, point cap and smoothed turbo height colors.
"""

import json

import mujoco
import numpy as np


def turbo(t):
    t = np.clip(t, 0, 1)[:, None]
    coefficients = np.array([
        [0.13572138, 4.61539260, -42.66032258, 132.13108234, -152.94239396, 59.28637943],
        [0.09140261, 2.19418839, 4.84296658, -14.18503333, 4.27729857, 2.82956604],
        [0.10667330, 12.64194608, -60.58204836, 110.36276771, -89.90310912, 27.34824973],
    ])
    return np.clip(sum(coefficients[:, k] * t ** k for k in range(6)), 0, 1)


class LidarReplay:
    def __init__(self, path, model, state):
        archive = np.load(path)
        params = json.loads(str(archive["params"]))
        self.xyz, self.dt, self.t0, self.first = (archive[key] for key in ("xyz", "dt", "t0", "first"))
        self.model, self.state, self.data = model, state, mujoco.MjData(model)
        self.site = model.site(params.get("mujoco_site_name", "mid360")).id
        self.site_body = model.site_bodyid[self.site]
        self.root = model.body_rootid[self.site_body]
        self.crop_body = model.body(params.get("viewer_crop_body", "base_link")).id
        self.boxes = np.array([float(x) for x in params.get("viewer_crop_boxes", "").split()]).reshape(-1, 6)
        self.voxel = float(params.get("viewer_voxel", "0.03"))
        self.cap = int(params.get("viewer_max_points", "4000"))
        self.radius = float(params.get("viewer_point_radius", "0.008"))
        self.max_range = float(params.get("max_range", "40"))
        self.frames, self.ends = [], []
        zlo = zhi = None
        for k in range(len(self.t0)):
            pos = self.select(k)
            if len(pos):
                z = np.sort(pos[:, 2])
                lo, hi = z[int(.02 * (len(z) - 1))], z[int(.98 * (len(z) - 1))]
                if hi - lo < .1:
                    lo, hi = .5 * (lo + hi) - .05, .5 * (lo + hi) + .05
                zlo, zhi = (lo, hi) if zlo is None else (zlo + .2 * (lo - zlo), zhi + .2 * (hi - zhi))
                rgba = np.column_stack([turbo((pos[:, 2] - zlo) / max(zhi - zlo, 1e-6)), np.ones(len(pos))])
            else:
                rgba = np.zeros((0, 4))
            self.frames.append((pos, rgba))
            last = self.first[k + 1] - 1
            self.ends.append(self.t0[k] + (self.dt[last] if last >= self.first[k] else 0.0))
        self.ends = np.asarray(self.ends)
        print(f"lidar replay: {len(self.frames)} recorded frames", flush=True)

    def select(self, k):
        m, d = self.model, self.data
        local = self.xyz[self.first[k]:self.first[k + 1]].astype(np.float64)
        if not len(local):
            return np.zeros((0, 3))
        times = self.t0[k] + self.dt[self.first[k]:self.first[k + 1]].astype(np.float64)
        world, robot = np.empty_like(local), np.zeros(len(local), bool)
        stamps, group = np.unique(times, return_inverse=True)
        for j, stamp in enumerate(stamps):
            rows = np.flatnonzero(group == j)
            self.state(d, stamp)
            mujoco.mj_kinematics(m, d)
            origin, rot = d.site_xpos[self.site], d.site_xmat[self.site].reshape(3, 3)
            ray = local[rows] @ rot.T
            world[rows] = origin + ray
            ray /= np.linalg.norm(ray, axis=1, keepdims=True)
            geom, distance = np.zeros(len(rows), np.int32), np.zeros(len(rows))
            mujoco.mj_multiRay(m, d, origin, ray.ravel(), None, 1, self.site_body,
                               geom, distance, None, len(rows), self.max_range)
            robot[rows] = (geom >= 0) & (m.body_rootid[m.geom_bodyid[np.maximum(geom, 0)]] == self.root)
        keep = ~robot
        if len(self.boxes):
            self.state(d, times[-1])
            mujoco.mj_kinematics(m, d)
            center, rot = d.xpos[self.crop_body], d.xmat[self.crop_body].reshape(3, 3)
            yaw = np.arctan2(rot[1, 0], rot[0, 0])
            rel = world - center
            p = np.column_stack([np.cos(yaw) * rel[:, 0] + np.sin(yaw) * rel[:, 1],
                                 -np.sin(yaw) * rel[:, 0] + np.cos(yaw) * rel[:, 1], rel[:, 2]])
            keep &= np.any([(p >= b[:3]).all(1) & (p <= b[3:]).all(1) for b in self.boxes], axis=0)
        index = np.flatnonzero(keep)
        if self.voxel > 0 and len(index):
            cells = np.floor(world[index] / self.voxel).astype(np.int64)
            _, first = np.unique(cells, axis=0, return_index=True)
            index = index[np.sort(first)]
        if len(index) > self.cap:
            index = index[(np.arange(self.cap) * len(index) / self.cap).astype(int)]
        return world[index]

    def draw(self, scene, stamp):
        k = np.searchsorted(self.ends, stamp, side="right") - 1
        if k < 0:
            return
        for pos, rgba in zip(*self.frames[k]):
            if scene.ngeom >= scene.maxgeom:
                break
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE,
                               np.array([self.radius, 0, 0]), pos, np.eye(3).ravel(), rgba.astype(np.float32))
            geom.category = mujoco.mjtCatBit.mjCAT_DECOR
            geom.emission, geom.specular, geom.shininess, geom.reflectance = .4, 0, 0, 0
            scene.ngeom += 1

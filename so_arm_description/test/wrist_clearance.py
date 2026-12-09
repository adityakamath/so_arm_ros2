"""
Reproducible, offline triangle-mesh check of the SO101 six-DOF wrist envelope.

Run with numpy and coal installed:
    python test/wrist_clearance.py --step-deg 10

Checks distal wrist/gripper/camera against the forearm and rear wrist, and yaw
assembly against the gripper/camera. The shoulder and elbow stay at zero: this
is a local wrist envelope check, not whole-arm collision planning. Expected
servo-horn mating regions are removed only for their own interface pair;
the rest of each adjacent mesh remains checked. Sampling does not prove continuous clearance or
cover
cables, printing tolerances or changes to the meshes.
"""

import argparse
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import coal
import numpy as np


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def origin(element):
    result = np.eye(4)
    if element is not None:
        r, p, y = map(float, element.get('rpy', '0 0 0').split())
        result[:3, :3] = rotation([0, 0, 1], y) @ rotation([0, 1, 0], p) @ rotation([1, 0, 0], r)
        result[:3, 3] = list(map(float, element.get('xyz', '0 0 0').split()))
    return result


class WristClearance:
    """Use Coal BVH triangle meshes, avoiding the false positives of convex hulls."""

    def __init__(self, path):
        path = Path(path).resolve()
        self.root = ET.parse(path).getroot()
        self.joints = self.root.findall('joint')
        self.geoms = []
        cache = {}
        for link in self.root.findall('link'):
            for index, collision in enumerate(link.findall('collision')):
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    raise ValueError('This checker expects mesh collision geometry')
                mesh_path = (path.parent / mesh.get('filename')).resolve()
                scale = tuple(map(float, mesh.get('scale', '1 1 1').split()))
                key = (mesh_path, scale)
                if key not in cache:
                    cache[key] = coal.MeshLoader().load(str(mesh_path), np.array(scale))
                self.geoms.append(
                    (
                        link.get('name'),
                        mesh_path.stem,
                        index,
                        cache[key],
                        origin(collision.find('origin')),
                    )
                )
        self.ancestors = {'base_footprint': set()}
        pending = self.joints.copy()
        while pending:
            for joint in pending[:]:
                parent = joint.find('parent').get('link')
                if parent not in self.ancestors:
                    continue
                child = joint.find('child').get('link')
                self.ancestors[child] = self.ancestors[parent] | (
                    {joint.get('name')} if joint.get('type') == 'revolute' else set()
                )
                pending.remove(joint)
        self.pairs = []
        distal = {
            'gripper_link',
            'moving_jaw_link',
            'wrist_camera_mount_link',
            'wrist_camera_body_link',
        }
        for a, b in itertools.combinations(range(len(self.geoms)), 2):
            la, lb = self.geoms[a][0], self.geoms[b][0]
            if la == lb:
                continue
            if (
                'wrist_yaw_link' in (la, lb)
                or (la in distal and lb in {'wrist_link', 'lower_arm_link'})
                or (lb in distal and la in {'wrist_link', 'lower_arm_link'})
            ):
                dependencies = sorted(self.ancestors[la] ^ self.ancestors[lb])
                self.pairs.append((a, b, dependencies))
        self.cache = {}
        self.interface_meshes = {}

    def poses(self, angles):
        links = {'base_footprint': np.eye(4)}
        pending = self.joints.copy()
        while pending:
            for joint in pending[:]:
                parent = joint.find('parent').get('link')
                if parent not in links:
                    continue
                transform = origin(joint.find('origin'))
                if joint.get('type') == 'revolute':
                    spin = np.eye(4)
                    axis = list(map(float, joint.find('axis').get('xyz').split()))
                    spin[:3, :3] = rotation(axis, angles.get(joint.get('name'), 0))
                    transform = transform @ spin
                links[joint.find('child').get('link')] = links[parent] @ transform
                pending.remove(joint)
        return [
            coal.Transform3s((links[link] @ local)[:3, :3], (links[link] @ local)[:3, 3])
            for link, _, _, _, local in self.geoms
        ]

    def label(self, index):
        link, mesh, number, _, _ = self.geoms[index]
        return f'{link}:{mesh}:{number}'

    def collision(self, a, b, poses):
        interface = (self.label(a), self.label(b))
        yaw_interface = interface == ('wrist_link:wrist_yaw_back:0', 'wrist_yaw_link:sts3215:0')
        roll_interface = interface == (
            'wrist_yaw_link:sts3215:1',
            'gripper_link:wrist_roll_follower_so101_v1:1',
        )
        geometry = self.geoms[b][3]
        if yaw_interface or roll_interface:
            if b not in self.interface_meshes:
                # Remove only triangles incident to the mating horn region, rather
                # than ignoring the entire adjacent body pair. Everything outside
                # this small region still participates in collision detection.
                vertices = geometry.vertices().copy()
                if yaw_interface:
                    # The servo casing ends below z=0.016 m; the positive-Z
                    # horn/spline intentionally enters the rear bracket.
                    mounting = vertices[:, 2] >= 0.016
                else:
                    mounting = (np.linalg.norm(vertices[:, :2], axis=1) < 0.012) & (
                        np.abs(vertices[:, 2]) < 0.002
                    )
                faces = np.array(
                    [
                        [geometry.tri_indices(i)[k] for k in range(3)]
                        for i in range(geometry.num_tris)
                    ],
                    dtype=np.int64,
                )
                faces = faces[~np.any(mounting[faces], axis=1)]
                cropped = coal.BVHModelOBBRSS()
                cropped.beginModel(len(faces), len(vertices))
                cropped.addVertices(vertices)
                cropped.addTriangles(faces)
                cropped.endModel()
                self.interface_meshes[b] = cropped
            geometry = self.interface_meshes[b]
        result = coal.CollisionResult()
        coal.collide(
            self.geoms[a][3], poses[a], geometry, poses[b], coal.CollisionRequest(), result
        )
        return result.isCollision()

    def collisions(self, angles):
        poses = None
        collisions = []
        for a, b, dependencies in self.pairs:
            key = (a, b, tuple(angles.get(name, 0) for name in dependencies))
            if key not in self.cache:
                if poses is None:
                    poses = self.poses(angles)
                self.cache[key] = self.collision(a, b, poses)
            if self.cache[key]:
                collisions.append((self.label(a), self.label(b)))
        return collisions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step-deg', type=float, default=10)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.step_deg <= 0:
        parser.error('--step-deg must be positive')
    checker = WristClearance(Path(__file__).resolve().parents[1] / 'urdf/so101/so101_6dof.urdf')
    names = ['wrist_yaw_joint', 'wrist_roll_joint', 'wrist_flex_joint', 'gripper_joint']
    values = []
    for name in names:
        limit = checker.root.find(f"joint[@name='{name}']/limit")
        low, high = (float(limit.get(k)) for k in ('lower', 'upper'))
        if name == 'gripper_joint':
            values.append(sorted({low, 0.0, high}))
        else:
            # Include both exact endpoints as well as the interior grid and zero.
            values.append(
                sorted(set(np.arange(low, high, np.radians(args.step_deg))) | {low, 0.0, high})
            )
    failures = []
    count = 0
    for pose in itertools.product(*values):
        angles = dict(zip(names, pose))
        collisions = checker.collisions(angles)
        count += 1
        if collisions:
            failures.append(
                {
                    'degrees': {k: float(np.degrees(v)) for k, v in angles.items()},
                    'pairs': collisions,
                }
            )
    report = {
        'poses': count,
        'step_deg': args.step_deg,
        'collision_poses': len(failures),
        'failures': failures,
        'unique_pair_checks': len(checker.cache),
        'scope': 'Local wrist/forearm, stock gripper and camera; shoulder/elbow at zero',
    }
    if args.output:
        args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'failures'}, indent=2))
    if failures:
        print(json.dumps(failures[:3], indent=2))
    return int(bool(failures))


if __name__ == '__main__':
    raise SystemExit(main())

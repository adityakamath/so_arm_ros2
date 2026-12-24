#!/usr/bin/env python3
"""Shared self-collision checking, used by joint_trajectory_bridge_node."""

from urllib.parse import urlparse
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation

try:
    import fcl
except ImportError as exc:
    fcl = None
    _FCL_IMPORT_ERROR = exc
else:
    _FCL_IMPORT_ERROR = None

try:
    from stl import mesh as stlmesh
except ImportError as exc:
    stlmesh = None
    _STL_IMPORT_ERROR = exc
else:
    _STL_IMPORT_ERROR = None


def _resolve_package_uri(uri: str) -> str:
    parsed = urlparse(uri)
    return get_package_share_directory(parsed.netloc) + parsed.path


def _origin_xyz_rpy(origin) -> tuple:
    """Return (xyz, rpy) tuples from a URDF <origin> element, or identity if it's absent."""
    if origin is None:
        return (0, 0, 0), (0, 0, 0)
    xyz = tuple(float(x) for x in origin.get('xyz', '0 0 0').split())
    rpy = tuple(float(x) for x in origin.get('rpy', '0 0 0').split())
    return xyz, rpy


class SelfCollisionChecker:
    """Checks a candidate joint configuration for self-intersecting links."""

    # collision_margin inflates the broad-phase proximity gate; intersection_margin is the
    # minimum penetration depth treated as a real collision.
    def __init__(
        self,
        urdf_xml: str,
        collision_margin: float = 0.01,
        intersection_margin: float = 0.0,
    ):
        if fcl is None:
            raise RuntimeError(
                'python-fcl is required for self-collision checking but is not installed. '
                'Install it with: pip install -r so_arm_control/requirements.txt '
                '(or disable self-collision checking via enable_self_collision_check:=false).'
            ) from _FCL_IMPORT_ERROR
        if stlmesh is None:
            raise RuntimeError(
                'numpy-stl is required for self-collision checking mesh loading '
                'but is not installed. '
                'Install it with: pip install -r so_arm_control/requirements.txt '
                '(or disable self-collision checking via enable_self_collision_check:=false).'
            ) from _STL_IMPORT_ERROR
        self._collision_margin = collision_margin
        self._intersection_margin = intersection_margin
        # enable_contact + a small margin: a bare is_collision would reject on the slightest
        # mesh-precision graze even with real clearance - identical every call, so built once.
        self._request = fcl.CollisionRequest(enable_contact=True)
        root = ElementTree.fromstring(urdf_xml)
        self._link_meshes = self._parse_link_meshes(root)
        self._parse_joints(root)
        adjacent_joint = self._find_adjacent_links()
        self._build_link_models()
        self._build_collision_objects()
        self._select_checked_pairs(adjacent_joint)
        self._build_joint_paths()

        # Static per checked_pairs entry - precomputed once so callers don't recompute it on
        # every round of every message (see joint_trajectory_bridge_node's retry loop).
        self.joints_between_cache = {
            (a, b): self.joints_between(a, b) for a, b in self.checked_pairs
        }

    def _parse_link_meshes(self, root) -> dict:
        """Return link -> collision meshes (path, xyz, rpy, scale) from the URDF."""
        link_meshes: dict[str, list] = {}  # link -> [(mesh_path, xyz, rpy, scale), ...]
        # Links whose <collision> has a primitive (box, cylinder, sphere): not modelled here, so
        # they are never checked. Exposed so the caller can say so instead of staying silent.
        self.unsupported_collision_links: list[str] = []
        for link in root.findall('link'):
            meshes = []
            for coll in link.findall('collision'):
                if coll.find('geometry/mesh') is None and coll.find('geometry') is not None:
                    self.unsupported_collision_links.append(link.get('name'))
                xyz, rpy = _origin_xyz_rpy(coll.find('origin'))
                mesh_el = coll.find('geometry/mesh')
                if mesh_el is not None:
                    # <mesh scale> is optional; some STLs (the camera mount) are in millimetres.
                    scale = np.array([float(s) for s in mesh_el.get('scale', '1 1 1').split()])
                    meshes.append(
                        (
                            _resolve_package_uri(mesh_el.get('filename')),
                            xyz,
                            rpy,
                            np.broadcast_to(scale, 3),
                        )
                    )
            if meshes:
                link_meshes[link.get('name')] = meshes
        return link_meshes

    def _parse_joints(self, root) -> None:
        """Read every joint, the child lists and the root link from the URDF."""
        self._joints: dict[str, dict] = {}  # name -> {parent, child, xyz, rpy, axis, type, limit}
        self._children_of: dict[str, list] = {}
        for joint in root.findall('joint'):
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            xyz, rpy = _origin_xyz_rpy(joint.find('origin'))
            axis_el = joint.find('axis')
            if axis_el is not None:
                axis = np.array([float(x) for x in axis_el.get('xyz').split()])
                length = np.linalg.norm(axis)
                # The rotation formula needs a unit axis; URDF does not require one.
                axis = tuple(axis / length) if length > 0 else (1.0, 0.0, 0.0)
            else:
                axis = (1.0, 0.0, 0.0)
            limit_el = joint.find('limit')
            if (
                limit_el is not None
                and limit_el.get('lower') is not None
                and limit_el.get('upper') is not None
            ):
                limit = (float(limit_el.get('lower')), float(limit_el.get('upper')))
            else:
                limit = None
            mimic_el = joint.find('mimic')
            mimic = None
            if mimic_el is not None:
                mimic = (
                    mimic_el.get('joint'),
                    float(mimic_el.get('multiplier', 1.0)),
                    float(mimic_el.get('offset', 0.0)),
                )
            self._joints[joint.get('name')] = {
                'parent': parent,
                'child': child,
                'xyz': xyz,
                'rpy': rpy,
                'axis': axis,
                'type': joint.get('type'),
                'limit': limit,
                'mimic': mimic,
            }
            self._children_of.setdefault(parent, []).append(joint.get('name'))

        self.mimic_joints = {name for name, j in self._joints.items() if j['mimic'] is not None}
        all_children = {j['child'] for j in self._joints.values()}
        all_parents = {j['parent'] for j in self._joints.values()}
        self._root_link = next(iter(all_parents - all_children))

    def _find_adjacent_links(self) -> dict:
        """Return frozenset(parent, child) -> joint name, and record the adjacent pairs."""
        # frozenset(parent, child) -> joint name - an adjacent pair's collision status depends
        # only on that one joint, so it can be swept exactly across its range.
        adjacent_joint = {
            frozenset((j['parent'], j['child'])): jname for jname, j in self._joints.items()
        }
        # Parent-child adjacency set used to apply a less aggressive penetration threshold for
        # kinematic neighbors that may have intentional shallow overlap at nominal poses.
        self._adjacent_pairs = set(adjacent_joint)
        return adjacent_joint

    def _build_link_models(self) -> None:
        """Build one FCL mesh model and bounding sphere per link."""
        self._link_models: dict[str, object] = {}
        # (local-frame center, radius) per link - a bounding-sphere reject before the far more
        # expensive mesh-vs-mesh FCL test (see _collide).
        self._link_bounds: dict[str, tuple] = {}
        for link, meshes in self._link_meshes.items():
            model = fcl.BVHModel()
            model.beginModel()
            all_verts = []
            for mesh_path, xyz, rpy, scale in meshes:
                R, t = Rotation.from_euler('xyz', rpy).as_matrix(), np.array(xyz)
                verts = stlmesh.Mesh.from_file(mesh_path).vectors.reshape(-1, 3) * scale @ R.T + t
                for i in range(0, len(verts), 3):
                    model.addTriangle(verts[i], verts[i + 1], verts[i + 2])
                all_verts.append(verts)
            model.endModel()
            self._link_models[link] = model
            all_verts = np.concatenate(all_verts, axis=0)
            center = (all_verts.min(axis=0) + all_verts.max(axis=0)) / 2.0
            radius = float(np.linalg.norm(all_verts - center, axis=1).max())
            self._link_bounds[link] = (center, radius)

    def _build_collision_objects(self) -> None:
        """Create the persistent per-link collision objects."""
        # Persistent per-link CollisionObjects (transform updated in place) - rebuilding one
        # fresh per check() call costs about as much as the collision test itself.
        self._link_objects: dict[str, object] = {
            link: fcl.CollisionObject(model, fcl.Transform())
            for link, model in self._link_models.items()
        }

    def _select_checked_pairs(self, adjacent_joint: dict) -> None:
        """Choose the link pairs that can really collide at run time."""
        links = list(self._link_models)
        # Keep ament's slice spacing where it differs from the formatter.
        # fmt: off
        candidate_pairs = [(a, b) for i, a in enumerate(links) for b in links[i + 1:]]
        # fmt: on

        # Pairs already touching at rest are a valid touch, not a collision - checked once since
        # non-adjacent links only get close by coincidence, not as a function of one joint.
        # (A mimic joint is left out: it follows its source, so the pose stays consistent.)
        rest_pose = {
            name: min(max(0.0, j['limit'][0]), j['limit'][1]) if j['limit'] else 0.0
            for name, j in self._joints.items()
            if j['mimic'] is None
        }
        non_adjacent = [
            (a, b) for a, b in candidate_pairs if frozenset((a, b)) not in adjacent_joint
        ]
        always_touching_at_rest = set(self._collide(rest_pose, non_adjacent))

        self.checked_pairs = []
        for a, b in candidate_pairs:
            jname = adjacent_joint.get(frozenset((a, b)))
            if jname is None:
                if (a, b) not in always_touching_at_rest:
                    self.checked_pairs.append((a, b))
                continue
            # Fixed adjacent links are a rigid assembly; any overlap/touch between them is
            # intentional and should never be treated as a runtime self-collision.
            if self._joints[jname]['type'] == 'fixed':
                continue
            # Adjacent pair: a rest-pose check alone would wrongly exclude a pair that only
            # collides once its joint bends far enough - sweep its full limit range instead.
            # A mimic joint only moves with its driver, so sweep the driver over its own range.
            driver = self._driver_joint(jname)
            limit = self._joints[driver]['limit']
            if limit is None:
                self.checked_pairs.append((a, b))  # no range info - always check, safest default
                continue
            lo, hi = limit
            if any(self._collide({driver: angle}, [(a, b)]) for angle in np.linspace(lo, hi, 40)):
                self.checked_pairs.append((a, b))

    def _build_joint_paths(self) -> None:
        """Record the joint path from the root to each link, for joints_between()."""
        # Joint path from root to each link, for joints_between() - freezing only joints
        # strictly between two links (not every commanded joint) avoids over-blocking.
        self._joint_path_to: dict[str, list] = {self._root_link: []}
        frontier = [self._root_link]
        while frontier:
            parent = frontier.pop()
            for jname in self._children_of.get(parent, []):
                child = self._joints[jname]['child']
                self._joint_path_to[child] = self._joint_path_to[parent] + [jname]
                frontier.append(child)

    def _driver_joint(self, jname: str) -> str:
        """The joint that really moves `jname`: itself, or the source of its (chain of) mimic."""
        seen = set()
        while self._joints[jname]['mimic'] is not None and jname not in seen:
            seen.add(jname)
            source = self._joints[jname]['mimic'][0]
            if source not in self._joints:
                break  # a mimic of a joint that does not exist: nothing can drive it
            jname = source
        return jname

    def joints_between(self, link_a: str, link_b: str) -> set:
        """
        Joints that set the relative pose of two links, as the joints that can be commanded.

        A mimic joint (a parallel gripper's jaws) cannot be commanded and is not measured; it is
        replaced by the joint that drives it, so a collision can be resolved by moving that one.
        """
        path_a = self._joint_path_to.get(link_a, [])
        path_b = self._joint_path_to.get(link_b, [])
        i = 0
        while i < len(path_a) and i < len(path_b) and path_a[i] == path_b[i]:
            i += 1
        return {self._driver_joint(name) for name in (*path_a[i:], *path_b[i:])}

    def _mimic_value(self, jname: str, joint_values: dict, _depth: int = 0) -> float:
        """Value of a mimic joint from its source, which may itself be a mimic."""
        source, multiplier, offset = self._joints[jname]['mimic']
        if source in joint_values:
            value = joint_values[source]
        elif source in self._joints and self._joints[source]['mimic'] is not None and _depth < 8:
            value = self._mimic_value(source, joint_values, _depth + 1)
        else:
            value = 0.0
        return multiplier * value + offset

    def _forward_kinematics(self, joint_values: dict) -> dict:
        """
        Return link name -> (R, t) world transform.

        joint_values maps a joint name to its angle (rad) or, for a prismatic joint, its position
        (m). A mimic joint follows the joint it mimics unless joint_values names it itself.
        """
        joint_values = dict(joint_values)
        for jname in self._joints:
            if jname not in joint_values and self._joints[jname]['mimic'] is not None:
                joint_values[jname] = self._mimic_value(jname, joint_values)
        transforms = {self._root_link: (np.eye(3), np.zeros(3))}
        frontier = [self._root_link]
        while frontier:
            parent = frontier.pop()
            R_p, t_p = transforms[parent]
            for jname in self._children_of.get(parent, []):
                j = self._joints[jname]
                R_j = Rotation.from_euler('xyz', j['rpy']).as_matrix()
                if j['type'] in ('revolute', 'continuous'):
                    axis = np.array(j['axis'])
                    angle = joint_values.get(jname, 0.0)
                    K = np.array(
                        [
                            [0, -axis[2], axis[1]],
                            [axis[2], 0, -axis[0]],
                            [-axis[1], axis[0], 0],
                        ]
                    )
                    R_j = R_j @ (np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K))
                offset = np.array(j['xyz'])
                if j['type'] == 'prismatic':
                    # Slides along its axis, expressed in the joint frame (after the origin).
                    offset = offset + R_j @ (np.array(j['axis']) * joint_values.get(jname, 0.0))
                R_c, t_c = R_p @ R_j, t_p + R_p @ offset
                transforms[j['child']] = (R_c, t_c)
                frontier.append(j['child'])
        return transforms

    def _collide(self, joint_values: dict, pairs: list[tuple[str, str]]) -> list[tuple[str, str]]:
        transforms = self._forward_kinematics(joint_values)
        links = {link for pair in pairs for link in pair}
        for link in links:
            self._link_objects[link].setTransform(fcl.Transform(*transforms[link]))
        world_centers = {
            link: transforms[link][1] + transforms[link][0] @ self._link_bounds[link][0]
            for link in links
        }
        colliding = []
        for a, b in pairs:
            # Cheap bounding-sphere reject before the expensive mesh-vs-mesh FCL test.
            ra, rb = self._link_bounds[a][1], self._link_bounds[b][1]
            center_dist = np.linalg.norm(world_centers[a] - world_centers[b])
            if center_dist > ra + rb + self._collision_margin:
                continue
            result = fcl.CollisionResult()
            fcl.collide(self._link_objects[a], self._link_objects[b], self._request, result)
            if result.is_collision:
                depth = max((c.penetration_depth for c in result.contacts), default=0.0)
                threshold = self._intersection_margin
                if frozenset((a, b)) in self._adjacent_pairs:
                    # Parent-child links have tiny nominal mesh overlap at rest - require deeper
                    # penetration for those pairs specifically to avoid over-clamping.
                    threshold = max(threshold, self._collision_margin)
                if depth > threshold:
                    colliding.append((a, b))
        return colliding

    def check(
        self,
        joint_values: dict,
        pairs: list[tuple[str, str]] | None = None,
    ) -> list[tuple[str, str]]:
        """Return colliding link pairs from the requested set or all tracked pairs."""
        return self._collide(joint_values, pairs if pairs is not None else self.checked_pairs)

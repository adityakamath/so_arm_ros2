"""
Extract the ElRobot parallel gripper from its STEP assembly into gripper_link STL files (metres).

    pip install cascadio trimesh numpy scipy
    python3 extract_pgripper_meshes.py Gripper.stp OUTPUT_DIR

Gripper.stp is hardware/pgripper/STEP/Gripper.stp of norma-core/norma-core (commit
78dd9f3774f16d0be0f5c7409943dbabc0d4096e). Also writes pgripper_params.json with the joint origins
and the joint origins that pgripper.module.xacro uses. See ../meshes/so101/pgripper/README.md.
"""

import json
import sys

import cascadio
import numpy as np
import trimesh

STEP, OUT = sys.argv[1], sys.argv[2]
cascadio.step_to_glb(STEP, f'{OUT}/Gripper_asm.glb')
sc = trimesh.load(f'{OUT}/Gripper_asm.glb')
W = {}
for node in sc.graph.nodes_geometry:
    T, g = sc.graph[node]
    m = sc.geometry[g].copy()
    m.apply_transform(T)
    m.apply_scale(1000.0)
    W[node] = m  # mm, assembly frame
base = W['Gripper_Base:1']
gear = W['Gripper Gear:1']
origin_mm = np.array(
    [gear.bounds.mean(0)[0], gear.bounds.mean(0)[1], base.bounds[1][2]]
)  # axis point on the mounting face (mm)
print('assembly-frame origin of gripper_link (mm):', np.round(origin_mm, 3))
Rz = np.array(
    [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
)  # Rz(-90 deg): asm +Y -> gl +X, asm -X -> gl +Y
A2G = np.eye(4)
A2G[:3, :3] = Rz
A2G[:3, 3] = -Rz @ origin_mm  # mm, assembly -> gripper_link


def to_gl(m, shift=(0, 0, 0)):
    out = m.copy()
    out.apply_transform(A2G)
    out.apply_translation(-np.array(shift) * 1000.0)
    out.apply_scale(0.001)
    return out


def merge(keys):
    return trimesh.util.concatenate([W[k] for k in keys])


def export(name, m):
    m.export(f'{OUT}/{name}.stl')


P = {}
export('pgripper_base', to_gl(base))
covers = merge(['Gripper_Base_Shield:1', 'Gripper_Base_Shield:2', 'Wiring_bracket:1'])
export('pgripper_covers', to_gl(covers))
servo = merge(['Servo ST3215:1_1', 'Servo Horn:1', 'Idler Horn:1'])
export('pgripper_servo', to_gl(servo))
mount = W['CameraMount_square32mm:1']
export('pgripper_camera_mount', to_gl(mount))
gear_c = (A2G @ np.append(gear.bounds.mean(0), 1))[:3] * 0.001  # gear centre in gl (m)
gear_c[0] = 0.0
gear_c[1] = 0.0  # on the axis
export('pgripper_gear', to_gl(gear, shift=gear_c))
P['gear_origin'] = gear_c.tolist()
jaw_c = {}
for key, name in (('Gripper_Jaw:1', 'jaw_a'), ('Gripper_Jaw:2', 'jaw_b')):
    c = (A2G @ np.append(W[key].bounds.mean(0), 1))[:3] * 0.001
    org = np.array([c[0], 0.0, gear_c[2]])
    export(f'pgripper_{name}', to_gl(W[key], shift=org))
    jaw_c[name] = org.tolist()
    P[f'{name}_origin'] = org.tolist()


# which side of the pinion each jaw's rack is on (gl y), from the jaw vertices level with the gear
def band(key):
    vertices = W[key].vertices
    return (A2G @ np.c_[vertices, np.ones(len(vertices))].T).T[:, :3] * 0.001


for key, name in (('Gripper_Jaw:1', 'jaw_a'), ('Gripper_Jaw:2', 'jaw_b')):
    v = band(key)
    sel = v[np.abs(v[:, 2] - gear_c[2]) < 0.003]
    near = sel[np.argsort(np.hypot(sel[:, 0] - 0, sel[:, 1]))[:200]]
    P[f'{name}_rack_side_y'] = float(near[:, 1].mean())
    P[f'{name}_centre_x'] = float(jaw_c[name][0])
# tool centre point: fingertip depth
tip_z = min(band('Gripper_Jaw:1')[:, 2].min(), band('Gripper_Jaw:2')[:, 2].min())
P['tip_z'] = float(tip_z)
P['base_bounds_gl_m'] = (to_gl(base).bounds).tolist()
# Masses are from the ElRobot URDF. Printed parts get the base's effective density, infill
# included.
dens = 0.046895455343164964 / to_gl(base).volume
P['rho_eff'] = dens
P['volumes_m3'] = {
    k: float(to_gl(m).volume)
    for k, m in (
        ('base', base),
        ('covers', covers),
        ('servo', servo),
        ('mount', mount),
        ('gear', gear),
        ('jaw_a', W['Gripper_Jaw:1']),
        ('jaw_b', W['Gripper_Jaw:2']),
    )
}
# Camera: the ElRobot's own model with the cable (above the board, z > 5.7 mm in the gripper frame)
# cut off. Its frame has the origin on the lens axis (Y = 61.68 mm) at the board back (z = 5.7 mm)
# and the lens along +Z, i.e. gripper_link turned half a turn about X.
camera = to_gl(W['UVC_Camera:1'])
keep = (camera.vertices[camera.faces][:, :, 2] <= 0.0057).all(axis=1)
camera = camera.submesh([np.where(keep)[0]], append=True)
body = np.eye(4)
body[:3, :3] = np.diag([1.0, -1.0, -1.0])
body[:3, 3] = [0.0, 0.06168, 0.0057]
camera.apply_transform(np.linalg.inv(body))
export('pgripper_camera', camera)
json.dump(P, open(f'{OUT}/pgripper_params.json', 'w'), indent=1)
print(
    json.dumps(
        {k: v for k, v in P.items() if k not in ('camera_body_in_gl', 'volumes_m3')}, indent=1
    )
)

"""Apply the selected Onshape group mass properties to the preliminary CAD USD.

Run with Isaac Sim Python and the USD libraries on PYTHONPATH. The drone body
selection includes the stationary arm servo; propellers are temporarily
lumped into the body until separate rotor bodies are implemented.
"""
import json
from pathlib import Path
import numpy as np
from pxr import Gf, Usd, UsdPhysics

assets = Path(__file__).resolve().parents[1] / 'assets' / 'drone_rr'
reference = json.loads((assets / 'cad_reference.json').read_text())
stage = Usd.Stage.Open(str(assets / 'drone_r_cad.usdc'))
if not stage:
    raise RuntimeError('Could not open CAD USD')
# Assembly XYZ -> drone FLU: (-Y, X, Z).
rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
pivot = np.array(reference['arm']['axis_point_drone_flu_m'])
for group, path, origin in [
    ('selected_fixed_drone', '/Drone/body', np.zeros(3)),
    ('moving_arm', '/Drone/arm', pivot),
]:
    data = dict(reference['onshape_mass_properties'][group])
    if group == 'selected_fixed_drone':
        # Temporarily lump propellers into the fixed body until separate
        # rotor rigid bodies are added; do not count them twice.
        parts = [data] + reference['onshape_mass_properties']['propellers']
        mass = sum(part['mass_g'] for part in parts)
        center = sum(part['mass_g'] * np.asarray(part['center_of_mass_mm']) for part in parts) / mass
        inertia = np.zeros((3, 3))
        for part in parts:
            delta = np.asarray(part['center_of_mass_mm']) - center
            inertia += np.asarray(part['inertia_g_mm2']) + part['mass_g'] * (np.dot(delta, delta) * np.eye(3) - np.outer(delta, delta))
        data.update(mass_g=mass, center_of_mass_mm=center, inertia_g_mm2=inertia)
    tensor = rotation @ np.asarray(data['inertia_g_mm2']) @ rotation.T * 1e-9
    values, axes = np.linalg.eigh(tensor)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    if min(values) <= 0:
        raise ValueError(f'{group} inertia is not positive definite')
    # Gf uses row-vector transforms; columns of axes are principal axes.
    matrix = Gf.Matrix3d(*axes.T.flatten().tolist())
    quat = matrix.ExtractRotation().GetQuat()
    props = UsdPhysics.MassAPI(stage.GetPrimAtPath(path))
    props.CreateMassAttr(data['mass_g'] / 1000)
    props.CreateCenterOfMassAttr(Gf.Vec3f(*(rotation @ np.asarray(data['center_of_mass_mm']) * .001 - origin)))
    props.CreateDiagonalInertiaAttr(Gf.Vec3f(*values))
    props.CreatePrincipalAxesAttr(Gf.Quatf(float(quat.GetReal()), Gf.Vec3f(*quat.GetImaginary())))
    print(group, 'mass kg',data['mass_g']/1000,'principal inertia kg m²', values)
stage.GetRootLayer().Save()

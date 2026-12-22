"""CAD single-hinge drone: measured Onshape groups, estimated propulsion."""
import json
import math
from pathlib import Path

ASSETS = Path(__file__).resolve().parent / 'assets' / 'drone_rr'

def load_cad_spec():
    from fast250 import load_fast250_spec
    ref = json.loads((ASSETS / 'cad_reference.json').read_text())
    groups = ref['onshape_mass_properties']
    # PX4's established ordering: front-right, rear-left, front-left, rear-right.
    props = groups['propellers']
    ordered = [props[i] for i in (0, 3, 1, 2)]
    spec = load_fast250_spec()
    bench = ref['motor_bench_reference']
    max_velocity = bench['max_rpm'] * 2 * math.pi / 60
    max_thrust = bench['max_thrust_g'] * .001 * 9.80665
    for rotor, prop in zip(spec['rotors'], ordered):
        x, y, z = prop['center_of_mass_mm']
        rotor['position'] = [-y*.001, x*.001, z*.001]
        rotor['mass'] = prop['mass_g']*.001
        rotor['max_velocity'] = max_velocity
        rotor['thrust_coefficient'] = max_thrust / max_velocity**2
    parts = [groups['selected_fixed_drone'], groups['moving_arm']] + props
    mass = sum(p['mass_g'] for p in parts)
    center_asm = [sum(p['mass_g']*p['center_of_mass_mm'][i] for p in parts)/mass for i in range(3)]
    spec.update(model='icon_cad_r', display_name='ICON CAD drone + one-joint arm', asset_name='icon_cad_r',
                total_mass=mass*.001, max_thrust=4*max_thrust, center_of_mass=[-center_asm[1]*.001,center_asm[0]*.001,center_asm[2]*.001],
                spawn_height=.20, rotors=spec['rotors'], rotor_positions=[r['position'] for r in spec['rotors']],
                ros_namespace='/isaac/icon_cad_r', camera=None, lidar=None, cad_arm=True)
    # The old primitive bodies do not describe this USD.
    spec.pop('bodies', None)
    spec['source_files'].append({'path': str(ASSETS / 'cad_reference.json')})
    spec['source_files'].append({'path': str(ASSETS / 'drone_r_cad.usdc')})
    spec['motor_hardware'] = ref['motor_hardware']
    spec['battery'] = ref['battery']
    spec['propeller_reference'] = ref['propeller_reference']
    spec['motor_bench_reference'] = bench
    spec['approximations'].extend(['Thrust is a quadratic fit to one full-throttle GEMFAN 5125 4S bench point, not the selected propeller; spin directions are unverified.',
                                   'Propeller center of mass approximates the thrust axis; verify motor centers.',
                                   'CAD mass properties may exclude real wiring or other unmodeled components.',
                                   'Collision geometry, arm limits, and actuator drive are provisional.'])
    return spec

def build_cad_usd(spec, output):
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    ref = json.loads((ASSETS / 'cad_reference.json').read_text())
    source = Usd.Stage.Open(str(ASSETS / 'drone_r_cad.usdc'))
    if not source.GetRootLayer().Export(str(output)):
        raise RuntimeError('Unable to export CAD stage')
    stage = Usd.Stage.Open(str(output)); root = '/Drone'
    body = stage.GetPrimAtPath(root+'/body')
    # The position servo's estimated internal PID applies torque itself.
    # Disable the USD drive to avoid applying two controllers.
    drive = UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(root+'/arm_joint'), 'angular')
    drive.CreateStiffnessAttr(0.0); drive.CreateDampingAttr(0.0)
    drive.CreateMaxForceAttr(1.0)
    # Replace lumped fixed+propeller properties with fixed group only.
    fixed = ref['onshape_mass_properties']['selected_fixed_drone']
    R = np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    vals, axes = np.linalg.eigh(R @ np.array(fixed['inertia_g_mm2']) @ R.T * 1e-9)
    if np.linalg.det(axes)<0: axes[:,0] *= -1
    q=Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat()
    mass=UsdPhysics.MassAPI(body); mass.CreateMassAttr(fixed['mass_g']*.001)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*(R @ np.array(fixed['center_of_mass_mm'])*.001)))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*vals));mass.CreatePrincipalAxesAttr(Gf.Quatf(float(q.GetReal()),Gf.Vec3f(*q.GetImaginary())))
    # Feet support the preliminary geometry; dimensions are not validated CAD collisions.
    for i,(x,y) in enumerate(((.055,.055),(.055,-.055),(-.055,.055),(-.055,-.055))):
        c=UsdGeom.Cube.Define(stage,f'{root}/body/foot{i}');c.CreateSizeAttr(1);c.AddTranslateOp().Set(Gf.Vec3d(x,y,-.075));c.AddScaleOp().Set(Gf.Vec3d(.015,.015,.03));UsdPhysics.CollisionAPI.Apply(c.GetPrim());c.CreateVisibilityAttr('invisible')
    props=ref['onshape_mass_properties']['propellers']; order=(0,3,1,2)
    for i,(rotor,idx) in enumerate(zip(spec['rotors'],order)):
        prop=props[idx]; path=f'{root}/rotor{i}'; obj=UsdGeom.Xform.Define(stage,path);obj.AddTranslateOp().Set(Gf.Vec3d(*rotor['position']));UsdPhysics.RigidBodyAPI.Apply(obj.GetPrim())
        m=UsdPhysics.MassAPI.Apply(obj.GetPrim());m.CreateMassAttr(.006);m.CreateCenterOfMassAttr(Gf.Vec3f(0));
        tensor=R @ np.array(prop['inertia_g_mm2']) @ R.T * 1e-9
        vals,axes=np.linalg.eigh(tensor)
        if np.linalg.det(axes)<0: axes[:,0]*=-1
        q=Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat();m.CreateDiagonalInertiaAttr(Gf.Vec3f(*vals));m.CreatePrincipalAxesAttr(Gf.Quatf(float(q.GetReal()),Gf.Vec3f(*q.GetImaginary())))
        joint=UsdPhysics.FixedJoint.Define(stage,f'{root}/rotor_joint{i}');joint.CreateBody0Rel().SetTargets([root+'/body']);joint.CreateBody1Rel().SetTargets([path]);joint.CreateLocalPos0Attr(Gf.Vec3f(*rotor['position']));joint.CreateLocalPos1Attr(Gf.Vec3f(0));joint.CreateCollisionEnabledAttr(False)
    stage.GetRootLayer().Save()
    return spec

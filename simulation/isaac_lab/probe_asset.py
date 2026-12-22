"""Generate an isolated CAD-probe USD while retaining prior mass properties."""
import math
import struct
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'simulation'/'isaac'))
from cad_vehicle import ASSETS, build_cad_usd, load_cad_spec

OUTPUT=ROOT/'build'/'isaac'/'icon_cad_probe_lab.usdc'
# Outward-facing end disk, determined from STEP tessellation in assembly frame.
TIP_LOCAL=(.23902,.023125,-.10066)
TIP_AXIS_LOCAL=(.9238795,0.,-.3826834)
TIP_RADIUS=.0045

def _visual(stage,path,filename,color):
    from pxr import UsdGeom,Gf,Vt
    with (ASSETS/filename).open('rb') as f:
        f.read(80);count=struct.unpack('<I',f.read(4))[0];raw=f.read()
    if len(raw)!=count*50:raise ValueError('Invalid binary STL: '+filename)
    tri=np.frombuffer(raw,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]))['v'].reshape(-1,3)
    xyz=np.empty_like(tri);xyz[:,0]=-tri[:,1]*.001-.029;xyz[:,1]=tri[:,0]*.001+.024925;xyz[:,2]=tri[:,2]*.001+.032
    mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz));mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(count,3,dtype=np.int32)));mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(count*3,dtype=np.int32)));mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])

def prepare_probe_asset():
    from pxr import Usd,UsdGeom,UsdPhysics,Gf,Sdf
    OUTPUT.parent.mkdir(parents=True,exist_ok=True)
    build_cad_usd(load_cad_spec(),OUTPUT)
    stage=Usd.Stage.Open(str(OUTPUT));arm=stage.GetPrimAtPath('/Drone/arm')
    before={k:arm.GetAttribute(k).Get() for k in ('physics:mass','physics:centerOfMass','physics:diagonalInertia','physics:principalAxes')}
    for path in ('/Drone/arm/cad','/Drone/arm/distal_servo_visual','/Drone/arm/collision'):
        if stage.GetPrimAtPath(path):stage.RemovePrim(path)
    _visual(stage,'/Drone/arm/updated_arm_visual','moving_arm_with_probe_mount.stl',(.23,.34,.40))
    _visual(stage,'/Drone/arm/probe_visual','probe_assembly.stl',(.13,.15,.17))
    # Provisional collision envelope; authored explicit mass/inertia stay unchanged.
    body=UsdGeom.Cube.Define(stage,'/Drone/arm/updated_arm_collision');body.CreateSizeAttr(1.)
    body.AddTranslateOp().Set(Gf.Vec3d(.085,.024925,-.035));body.AddOrientOp().Set(Gf.Quatf(math.cos(math.pi/16),Gf.Vec3f(0,math.sin(math.pi/16),0)));body.AddScaleOp().Set(Gf.Vec3d(.18,.048,.034));body.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(body.GetPrim())
    tip=UsdGeom.Sphere.Define(stage,'/Drone/arm/probe_tip_collision');tip.CreateRadiusAttr(TIP_RADIUS)
    tip.AddTranslateOp().Set(Gf.Vec3d(*(x-TIP_RADIUS*n for x,n in zip(TIP_LOCAL,TIP_AXIS_LOCAL))))
    tip.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(tip.GetPrim());tip.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
    tip.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.001)
    tip.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
    after={k:arm.GetAttribute(k).Get() for k in before}
    if before!=after:raise RuntimeError('Arm mass properties unexpectedly changed')
    stage.GetRootLayer().Save()
    return OUTPUT

"""Attach extracted distal servo STL as a visual-only child of the arm."""
import struct
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, Gf, Vt
p=Path(__file__).resolve().parents[1]/'assets'/'drone_rr'
source=p/'distal_servo_cad.stl';usd=p/'drone_r_cad.usdc'
with source.open('rb') as f:
 f.read(80); count=struct.unpack('<I',f.read(4))[0]; raw=f.read()
if len(raw)!=50*count:raise ValueError('Invalid STL')
triangles=np.frombuffer(raw,dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]))['v'].reshape(-1,3)
xyz=np.empty_like(triangles);xyz[:,0]=-triangles[:,1]*.001-.029;xyz[:,1]=triangles[:,0]*.001+.024925;xyz[:,2]=triangles[:,2]*.001+.032
stage=Usd.Stage.Open(str(usd));mesh=UsdGeom.Mesh.Define(stage,'/Drone/arm/distal_servo_visual');mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz));mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(count,3,dtype=np.int32)));mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(count*3,dtype=np.int32)));mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDisplayColorAttr([Gf.Vec3f(.12,.14,.16)]);stage.GetRootLayer().Save();print('Servo visual triangles:',count)

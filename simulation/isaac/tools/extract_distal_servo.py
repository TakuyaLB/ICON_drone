"""Extract distal LX-16A component geometry from the supplied STEP assembly.

Requires cadquery-ocp and its VTK dependency. Component selection uses the
Onshape subassembly and distal end of its assembly-frame bounding box. Output
STL is in assembly coordinates, millimetres; no physical mass is inferred.
"""
from pathlib import Path
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.collections import Sequence_TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

assets=Path(__file__).resolve().parents[1]/'assets'/'drone_rr'
r=STEPCAFControl_Reader();r.ReadFile(str(assets/'Full_Assembly.step'))
d=TDocStd_Document(TCollection_ExtendedString('BinXCAF'))
if not r.Transfer(d): raise RuntimeError('STEP transfer failed')
t=XCAFDoc_DocumentTool.ShapeTool_s(d.Main());roots=Sequence_TDF_Label();t.GetFreeShapes(roots)
def name(l):
 a=TDataStd_Name();return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else ''
children=Sequence_TDF_Label();t.GetComponents_s(next(iter(roots)),children)
builder=BRep_Builder();compound=TopoDS_Compound();builder.MakeCompound(compound);found=0
for item in children:
 if name(item) != 'Links <1>':continue
 ref=TDF_Label();t.GetReferredShape_s(item,ref);parts=Sequence_TDF_Label();t.GetComponents_s(ref,parts)
 for part in parts:
  if name(part)=='Part 1':continue
  shape=t.GetShape_s(part).Moved(t.GetLocation_s(item));box=Bnd_Box();BRepBndLib.Add_s(shape,box)
  if box.IsVoid():continue
  if box.CornerMax().Y() < -200:
   builder.Add(compound,shape);found+=1;print(name(part),flush=True)
if not found:raise RuntimeError('No distal servo components found')
BRepMesh_IncrementalMesh(compound,.2,False,.5,True).Perform()
w=StlAPI_Writer();w.ASCIIMode=False
if not w.Write(compound,str(assets/'distal_servo_cad.stl')):raise RuntimeError('STL write failed')
print('Extracted',found,'distal components')

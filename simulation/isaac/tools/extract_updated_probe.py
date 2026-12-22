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
p=assets/'ICON_with_probe.step';r=STEPCAFControl_Reader();r.ReadFile(str(p));d=TDocStd_Document(TCollection_ExtendedString('BinXCAF'));assert r.Transfer(d);t=XCAFDoc_DocumentTool.ShapeTool_s(d.Main())
def name(l):
 a=TDataStd_Name();return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else ''
roots=Sequence_TDF_Label();t.GetFreeShapes(roots);items=Sequence_TDF_Label();t.GetComponents_s(next(iter(roots)),items)
for item in items:
 n=name(item)
 if n not in ('Probe assembly <1>','Links <1>'):continue
 if n.startswith('Probe'):
  parts=[t.GetShape_s(item)];label='probe'
 else:
  label='moving_link';ref=TDF_Label();t.GetReferredShape_s(item,ref);children=Sequence_TDF_Label();t.GetComponents_s(ref,children);parts=[]
  for child in children:
   shape=t.GetShape_s(child).Moved(t.GetLocation_s(item));box=Bnd_Box();BRepBndLib.Add_s(shape,box)
   if box.IsVoid():continue
   mn=box.CornerMin();mx=box.CornerMax()
   if mn.Y() < -150:parts.append(shape);print('moving:',name(child),round(mn.Y(),2),round(mx.Y(),2),flush=True)
 builder=BRep_Builder();comp=TopoDS_Compound();builder.MakeCompound(comp)
 for p in parts:builder.Add(comp,p)
 BRepMesh_IncrementalMesh(comp,.15,False,.35,True).Perform();w=StlAPI_Writer();w.ASCIIMode=False
 out=str(assets/('probe_assembly.stl' if label=='probe' else 'moving_arm_with_probe_mount.stl'));assert w.Write(comp,out);print('EXTRACTED',label,len(parts),out,flush=True)

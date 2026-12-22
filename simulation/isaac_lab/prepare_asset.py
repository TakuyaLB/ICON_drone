"""Rebuild the local Lab USD from the CAD reference and measured mass data."""
import sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'simulation'/'isaac'))
from cad_vehicle import build_cad_usd,load_cad_spec

def prepare_asset():
    output=root/'build'/'isaac'/'icon_cad_r_lab.usdc'
    output.parent.mkdir(parents=True,exist_ok=True)
    build_cad_usd(load_cad_spec(),output)
    # Collision-only probe surrogate; no extra mass is assigned.
    from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf
    stage=Usd.Stage.Open(str(output))
    tip=UsdGeom.Sphere.Define(stage,'/Drone/arm/probe_tip_collision')
    tip.CreateRadiusAttr(.0045)
    tip.AddTranslateOp().Set(Gf.Vec3d(.274,.024925,-.028))
    tip.CreateVisibilityAttr('invisible')
    UsdPhysics.CollisionAPI.Apply(tip.GetPrim())
    tip.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
    tip.GetPrim().CreateAttribute('physxCollision:contactOffset', Sdf.ValueTypeNames.Float).Set(.001)
    tip.GetPrim().CreateAttribute('physxCollision:restOffset', Sdf.ValueTypeNames.Float).Set(0.)
    stage.GetRootLayer().Save()
    return output

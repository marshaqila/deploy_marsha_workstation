"""
Script to inspect USD file and find robot prim paths.
Usage: ./python.sh inspect_usd.py <path_to_usd_file>
"""

import sys

# Must initialize Isaac Sim BEFORE importing pxr
from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp({"headless": True})

# Now we can import pxr
from pxr import Usd, UsdGeom, UsdPhysics

def inspect_usd(usd_path):
    print(f"\n{'='*80}")
    print(f"Inspecting USD: {usd_path}")
    print(f"{'='*80}\n")
    
    stage = Usd.Stage.Open(usd_path)
    if not stage:
        print(f"Error: Could not open USD file: {usd_path}")
        return
    
    print("All Prims in stage:")
    print("-" * 80)
    
    articulation_roots = []
    xforms = []
    
    for prim in stage.Traverse():
        depth = len(prim.GetPath().pathString.split('/')) - 2
        indent = "  " * depth
        prim_type = prim.GetTypeName()
        prim_path = prim.GetPath()
        
        # Check if it's an articulation root
        is_articulation = prim.HasAPI(UsdPhysics.ArticulationRootAPI)
        
        info = f"{indent}{prim_path} [{prim_type}]"
        if is_articulation:
            info += " ⭐ ARTICULATION ROOT"
            articulation_roots.append(str(prim_path))
        
        print(info)
        
        # Collect top-level xforms
        if prim_type in ["Xform", "Scope"] and depth == 1:
            xforms.append(str(prim_path))
    
    print("\n" + "="*80)
    print("Summary:")
    print("="*80)
    
    if articulation_roots:
        print(f"\n✓ Found {len(articulation_roots)} Articulation Root(s):")
        for path in articulation_roots:
            print(f"  → {path}")
    else:
        print("\n✗ No articulation roots found")
    
    if xforms:
        print(f"\n  Top-level Xforms/Scopes (potential robot containers):")
        for path in xforms:
            print(f"  → {path}")
    
    # Try to find joints
    print("\n" + "="*80)
    print("Looking for joints:")
    print("="*80)
    
    joints = []
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint) or "joint" in prim.GetName().lower():
            joints.append(str(prim.GetPath()))
    
    if joints:
        print(f"\nFound {len(joints)} joint(s):")
        for i, joint in enumerate(joints[:20]):  # Show first 20
            print(f"  {i+1}. {joint}")
        if len(joints) > 20:
            print(f"  ... and {len(joints) - 20} more")
    else:
        print("\n✗ No joints found")
    
    print("\n" + "="*80)
    print("Recommended prim paths to try:")
    print("="*80)
    if articulation_roots:
        print(f"\n  Use this path: {articulation_roots[0]}")
    elif xforms:
        print(f"\n  Try these paths:")
        for path in xforms[:5]:
            print(f"    - {path}")
    print()

if __name__ == "__main__":
    if len(sys.argv) < 2:
        usd_path = "/home/humanoid/HoangAnh/sandbox_ws/src/launch_scripts/isaacsim/ChangeIMU_Original/fixedPelvis.usd"
        print(f"No USD path provided, using default: {usd_path}")
    else:
        usd_path = sys.argv[1]
    
    inspect_usd(usd_path)
    simulation_app.close()

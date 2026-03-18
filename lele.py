import onnx

model_path = "/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_2.onnx"   # ganti dengan path ONNX kamu

model = onnx.load(model_path)

print("\n=== METADATA ===")
for prop in model.metadata_props:
    print(f"{prop.key}: {prop.value}")

print("\n=== INPUT SHAPES ===")
for inp in model.graph.input:
    shape = []
    for dim in inp.type.tensor_type.shape.dim:
        shape.append(dim.dim_value)
    print(inp.name, shape)

print("\n=== OUTPUT NAMES ===")
for out in model.graph.output:
    print(out.name)
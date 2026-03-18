import onnx

model = onnx.load("/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_2.onnx")

for inp in model.graph.input:
    print("Input name:", inp.name)
    shape = [d.dim_value for d in inp.type.tensor_type.shape.dim]
    print("Shape:", shape)
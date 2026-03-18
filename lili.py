import onnx

model = onnx.load("/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_2.onnx")

print("Opsets:")
for o in model.opset_import:
    print("domain=", repr(o.domain), "version=", o.version)

print("\nNodes:")
for n in model.graph.node:
    if n.op_type == "Cast":
        print("name:", n.name)
        print("inputs:", list(n.input))
        print("outputs:", list(n.output))
        print("attrs:", [(a.name, onnx.helper.get_attribute_value(a)) for a in n.attribute])
        print("---")
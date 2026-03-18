import onnxruntime as ort

model_path = "/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_2.onnx"
sess = ort.InferenceSession(model_path)
print("loaded ok")
print([i.name for i in sess.get_inputs()])
print([o.name for o in sess.get_outputs()])
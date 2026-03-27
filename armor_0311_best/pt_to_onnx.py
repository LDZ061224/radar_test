from ultralytics import YOLO

# 加载官方模型
model = YOLO("yolov8s.pt")  # 加载官方预训练模型[^68^]

# 或加载自定义训练的模型
model = YOLO("best.pt")  # 加载自定义训练的模型[^68^]

# 导出模型为 ONNX 格式
model.export(format="onnx", dynamic=True)  # 导出为 ONNX 格式，支持动态批量大小[^68^]

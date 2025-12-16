from ultralytics import YOLO
import logging
import os

# 确保 log 文件夹存在
log_dir = "./logs"
os.makedirs(log_dir, exist_ok=True)
log_file = os.path.join(log_dir, "yolov8_training.log")

# 获取 ultralytics 内部 logger
logger = logging.getLogger('ultralytics')
logger.setLevel(logging.DEBUG)  # DEBUG/INFO/ERROR，按需调整

# 文件输出 Handler
file_handler = logging.FileHandler(log_file, mode='a', encoding='utf-8')
file_handler.setLevel(logging.DEBUG)
file_formatter = logging.Formatter('%(asctime)s [%(levelname)s] %(message)s')
file_handler.setFormatter(file_formatter)
logger.addHandler(file_handler)

# Load a model pretrained on Open Images V7
model = YOLO("yolov8s.pt")  # or yolov8n.pt, yolov8m.pt, yolov8l.pt, yolov8x.pt

# Train the model: Here training code for Yolov8x on DTLD dataset
model.train(data='config/trafficlight.yaml',

            name="yolo8-traffic-light-detection_new",
            plots=True,

            ## training:
            epochs=500,
            imgsz=[320, 240],
            workers=0,   
            patience=30, # early stopping patience

            ## batch size
            device=[0],
            batch=2,
            nbs=2,  # 等效总 batch=4
            amp=True,

            ## optimizer
            optimizer="SGD",
            lr0=0.005,
            lrf=0.001,
            cos_lr=True,

            ## warmup
            warmup_bias_lr=0.0,
            warmup_epochs=3,

            ## data augmentation
            label_smoothing=0.001,
            mosaic=0.3,  # 拼接概率
            close_mosaic=3,  
            scale=0.3,
            degrees=10,
            translate=0.05,
            save_period=10,
            fliplr=0,  
            mixup=0.0,
            shear=0.05,
            copy_paste=0.05,
            )


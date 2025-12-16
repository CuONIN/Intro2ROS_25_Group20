#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from perception_msgs.msg import BoundingBox, BoundingBoxes, TrafficState
from rostopic import get_topic_type
from ultralytics import YOLO
from std_msgs.msg import Float64
from geometry_msgs.msg import Point
import threading
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped

class Yolov8TrafficLightDetector:
    def __init__(self):
        # ROS params
        self.device = rospy.get_param("~device", "cpu")
        self.weights = rospy.get_param("~weights")
        self.publish_image = rospy.get_param("~publish_image", False)
        self.view_image = rospy.get_param("~view_image", False)
        self.line_thickness = rospy.get_param("~line_thickness", 2)
        self.input_image_topic = rospy.get_param("~input_image_topic", "/camera/image_raw")
        self.depth_image_topic = rospy.get_param("~depth_image_topic", "/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw")
        self.camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/camera_info")
        self.output_topic = rospy.get_param("~output_topic", "/perception/detections")
        self.output_traffic_state_topic = rospy.get_param("~output_traffic_state_topic", "/perception/traffic_state")
        self.output_image_topic = rospy.get_param("~output_image_topic", "/perception/boundingbox_image")
        self.output_distance_topic = rospy.get_param("~output_distance_topic", "/traffic_light_distance")
        #self.output_3d_point_topic = rospy.get_param("~output_3d_point_topic", "/traffic_light_3d_point")
        
        # Frame parameters
        self.camera_frame = rospy.get_param("~camera_frame", "camera_link")
        self.vehicle_frame = rospy.get_param("~vehicle_frame", "base_link")
        
        # Load YOLOv8 model
        self.conf_thres = 0.45
        self.iou_thres = 0.4
        self.max_det = 10
        self.model = YOLO(self.weights)
        self.model.fuse()
        self.bridge = CvBridge()

        # Topic subscriptions and publications
        _, image_topic, _ = get_topic_type(self.input_image_topic, blocking=True)
        self.image_sub = rospy.Subscriber(image_topic, Image, self.callback, queue_size=1)
        self.depth_sub = rospy.Subscriber(self.depth_image_topic, Image, self.depth_callback, queue_size=1)
        
        self.pred_pub = rospy.Publisher(self.output_topic, BoundingBoxes, queue_size=1)
        self.traffic_state_pub = rospy.Publisher(self.output_traffic_state_topic, TrafficState, queue_size=1)
        self.distance_pub = rospy.Publisher(self.output_distance_topic, Float64, queue_size=1)
        # self.point_3d_pub = rospy.Publisher(self.output_3d_point_topic, PointStamped, queue_size=1)
        if self.publish_image:
            self.image_pub = rospy.Publisher(self.output_image_topic, Image, queue_size=1)

        # Color map：0-green，1-yellow，2-red
        self.color_map = {
            0: ('green', (0, 255, 0)),
            1: ('yellow', (0, 255, 255)),
            2: ('red', (0, 0, 255))
        }
        
        
        self.depth_image = None
        self.depth_time = rospy.Time()
        self.depth_lock = threading.Lock()
        
        # Camera parameters
        # 创建一个默认的相机内参矩阵：
        #[240,0 320], [0, 240, 240], [0, 0, 1]
        self.camera_matrix = np.array([[240, 0, 320],
                                        [0, 240, 240],
                                        [0, 0, 1]], dtype=np.float32)
        self.dist_coeffs = np.zeros(5, dtype=np.float32)  # 假设没有畸变
        self.camera_info_received = True
        
        # TF2 Buffer for coordinate transformation
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.publish_distance_flag = False

    # def camera_info_callback(self, msg):
    #     """Camera info callback function to get camera parameters."""
    #     if not self.camera_info_received:
    #         self.camera_matrix = np.array(msg.K).reshape(3, 3)
    #         self.dist_coeffs = np.array(msg.D)
    #         self.camera_info_received = True
    #         rospy.loginfo("Camera info received:")
    #         rospy.loginfo("Camera matrix:\n%s", self.camera_matrix)
    #         rospy.loginfo("Distortion coefficients: %s", self.dist_coeffs)

    def depth_callback(self, msg):
        """Depth image callback function"""
        try:
            with self.depth_lock:
                # Support different depth encodings
                if msg.encoding == "32FC1":
                    self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
                elif msg.encoding == "16UC1":
                    self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
                    self.depth_image = self.depth_image.astype(np.float32)
                else:
                    rospy.logwarn("Unsupported depth encoding: %s", msg.encoding)
                    return
                    
                self.depth_time = msg.header.stamp
                rospy.loginfo_once("Depth image received and converted, encoding: %s", msg.encoding)
        except Exception as e:
            rospy.logerr("Error converting depth image: %s", str(e))

    def pixel_to_camera_coordinates(self, u, v, depth):
        """Convert pixel coordinates to camera coordinates."""
        if self.camera_matrix is None:
            rospy.logwarn("Camera matrix not available")
            return None
            
        # Get camera intrinsic parameters
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        
        # Convert pixel coordinates to camera coordinates
        x = (u - cx) * depth / fx
        y = (v - cy) * depth / fy
        z = depth
        
        return np.array([x, y, z])

    def transform_to_vehicle_frame(self, point_camera, header):
        """From camera coordinates to vehicle frame"""
        try:
            # create PointStamped message
            point_stamped = PointStamped()
            point_stamped.header = header
            point_stamped.header.frame_id = self.camera_frame
            point_stamped.point.x = point_camera[0]
            point_stamped.point.y = point_camera[1]
            point_stamped.point.z = point_camera[2]
            
            # TO vehicle frame
            transform = self.tf_buffer.lookup_transform(
                self.vehicle_frame, 
                self.camera_frame, 
                header.stamp,
                rospy.Duration(0.1)
            )
            
            point_vehicle = tf2_geometry_msgs.do_transform_point(point_stamped, transform)
            return point_vehicle
            
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn("TF transform failed: %s", str(e))
            return None

    def calculate_traffic_light_distance(self, x1, y1, x2, y2, header):
        """Calculate the distance to the traffic light in the vehicle frame"""
        with self.depth_lock:
            if self.depth_image is None:
                rospy.logwarn("No depth image available")
                return None, None
            
            if not self.camera_info_received:
                rospy.logwarn("Camera info not available")
                return None, None
            
            # Ensure bounding box coordinates are within image bounds
            h, w = self.depth_image.shape
            x1 = max(0, min(x1, w-1))
            x2 = max(0, min(x2, w-1))
            y1 = max(0, min(y1, h-1))
            y2 = max(0, min(y2, h-1))
            
            if x1 >= x2 or y1 >= y2:
                rospy.logwarn("Invalid bounding box coordinates")
                return None, None
            
            # Calculate the center of the bounding box
            center_u = (x1 + x2) // 2
            center_v = (y1 + y2) // 2
            
            # Extract depth value from the depth image
            depth_crop = self.depth_image[y1:y2, x1:x2]
            valid_depths = depth_crop[(depth_crop > 0) & 
                                    (depth_crop < np.inf) & 
                                    np.isfinite(depth_crop)]
            
            if valid_depths.size == 0:
                rospy.logwarn("No valid depth values in bounding box")
                return None, None
            
            
            median_depth = np.median(valid_depths)
            
            #（optional）MM to Meters conversion
            if median_depth > 100:  # 假设单位是毫米
                depth_meters = median_depth / 1000.0
            else:
                depth_meters = median_depth
            
            # from pixel to camera coordinates
            point_camera = self.pixel_to_camera_coordinates(center_u, center_v, depth_meters)
            if point_camera is None:
                return None, None
            
            # transform to vehicle frame
            point_vehicle = self.transform_to_vehicle_frame(point_camera, header)
            if point_vehicle is None:
                # If TF transform fails, return depth in camera frame
                rospy.logwarn("Using camera frame distance due to TF failure")
                return depth_meters, None
            
            # calculate distance in vehicle frame
            # vehicle_distance = np.sqrt(
            #     point_vehicle.point.x**2 + 
            #     point_vehicle.point.y**2 + 
            #     point_vehicle.point.z**2
            # )
            vehicle_distance = point_vehicle.point.x  # ← Just use x for distance in forward direction
            
            rospy.loginfo("Traffic light position - Camera: [%.2f, %.2f, %.2f], Vehicle: [%.2f, %.2f, %.2f], Distance: %.2f m",
                         point_camera[0], point_camera[1], point_camera[2],
                         point_vehicle.point.x, point_vehicle.point.y, point_vehicle.point.z,
                         vehicle_distance)
            
            return vehicle_distance, point_vehicle

    def callback(self, data):
        """Image callback function for YOLOv8 traffic light detection."""
        # Check if depth image is available
        current_time = data.header.stamp
        if self.depth_image is None:
            rospy.logwarn_throttle(1.0, "No depth image available yet")
        else:
            # Check if depth image is synchronized with the current image
            time_diff = abs((current_time - self.depth_time).to_sec())
            if time_diff > 0.1:  # 100ms threshold
                rospy.logwarn_throttle(1.0, "Depth image time sync issue: %.3f s", time_diff)
        
        # Convert ROS Image to OpenCV format
        try:
            im = self.bridge.imgmsg_to_cv2(data, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr("Error converting image: %s", str(e))
            return

        # Run YOLOv8 inference
        try:
            
            #results = self.model.predictor(im,)
            results = self.model.predict(
            im,
            conf=self.conf_thres,
            iou=self.iou_thres,
            device=self.device,
            max_det=self.max_det,
            verbose=False
        )
            result = results[0]
            boxes = result.boxes
        except Exception as e:
            rospy.logerr("YOLO detection error: %s", str(e))
            return

        
        im_draw = im.copy()
        bounding_boxes = BoundingBoxes()
        bounding_boxes.header = data.header
        bounding_boxes.image_header = data.header

        find_center_red_or_yellow = False
        distance = None
        found_once = False
        # Process detection results
        if boxes is not None:
            for box in boxes:
                cls = int(box.cls[0])
                conf = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])

                if cls in self.color_map:
                    color_name, color_bgr = self.color_map[cls]

                    
                    # Create bounding box message
                    bounding_box = BoundingBox()
                    bounding_box.Class = color_name
                    bounding_box.probability = conf
                    bounding_box.xmin = x1
                    bounding_box.ymin = y1
                    bounding_box.xmax = x2
                    bounding_box.ymax = y2
                    bounding_boxes.bounding_boxes.append(bounding_box)

                    # Publish traffic state 
                    # Only one traffic light in the middle is used to sentence the traffic state
                    if (not find_center_red_or_yellow and x1 > 0.3 * im.shape[1] and x2 < 0.7 * im.shape[1] and color_name in ["red", "yellow"]):
                        
                        find_center_red_or_yellow = True
                        self.publish_distance_flag = True
                    
                        if not found_once:
                            distance, point_3d = self.calculate_traffic_light_distance(x1, y1, x2, y2, data.header)
                            found_once = True


                    # if distance is not None:
                    #     self.distance_pub.publish(Float64(distance))
                    #     rospy.loginfo("Traffic light detected: %s (conf: %.2f, distance: %.2f m)", 
                    #                 color_name, conf, distance)
                        
                    #     # Publish 3D point in vehicle frame
                    #     # if point_3d is not None:
                    #     #     self.point_3d_pub.publish(point_3d)
                    # else:
                    #     rospy.loginfo("Traffic light detected: %s (conf: %.2f, distance: N/A)", 
                    #                 color_name, conf)

                    # Draw bounding box and label on the image
                    if self.publish_image or self.view_image:
                        cv2.rectangle(im_draw, (x1, y1), (x2, y2), color_bgr, self.line_thickness)
                        
                        # Draw label with confidence and distance
                        if distance is not None:
                            label = f"{color_name} {conf:.2f} {distance:.2f}m"
                        else:
                            label = f"{color_name} {conf:.2f}"
                        
                        # Calculate label size and draw background rectangle
                        (label_w, label_h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                        cv2.rectangle(im_draw, (x1, y1 - label_h - 10), (x1 + label_w, y1), color_bgr, -1)
                        cv2.putText(im_draw, label, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        # Publish traffic state
        traffic_state = TrafficState()
        traffic_state.is_red = find_center_red_or_yellow
        self.traffic_state_pub.publish(traffic_state)
        if distance is not None:
            self.distance_pub.publish(Float64(distance))
        # Publish bounding boxes
        self.pred_pub.publish(bounding_boxes)
        
        # Publish the processed image if required
        if self.publish_image:
            try:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(im_draw, "bgr8"))
            except Exception as e:
                rospy.logerr("Error publishing image: %s", str(e))
                
        if self.view_image:
            cv2.imshow("YOLOv8 Traffic Light Detection", im_draw)
            cv2.waitKey(1)

if __name__ == "__main__":
    rospy.init_node("yolov8_trafficlight_ros", anonymous=True)
    detector = Yolov8TrafficLightDetector()
    rospy.spin()

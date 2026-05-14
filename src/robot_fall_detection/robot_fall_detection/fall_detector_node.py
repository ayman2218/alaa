#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String, Float32
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import mediapipe as mp
from collections import deque
import time

class FallDetectorNode(Node):
    def __init__(self):
        super().__init__('fall_detector_node')
        self.declare_parameter('model_type', 'st_gcn')
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('alert_topic', '/fall_detection/alert')
        self.declare_parameter('fall_detection_threshold', 0.7)
        self.declare_parameter('fall_height_threshold', 0.5)
        self.declare_parameter('immobility_time_threshold', 3.0)
        self.declare_parameter('min_detection_confidence', 0.5)
        self.declare_parameter('min_tracking_confidence', 0.5)
        self.declare_parameter('debug_mode', True)
        
        self.model_type = self.get_parameter('model_type').value
        camera_topic = self.get_parameter('camera_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        alert_topic = self.get_parameter('alert_topic').value
        self.fall_threshold = self.get_parameter('fall_detection_threshold').value
        self.height_threshold = self.get_parameter('fall_height_threshold').value
        self.immobility_threshold = self.get_parameter('immobility_time_threshold').value
        self.min_detect_conf = self.get_parameter('min_detection_confidence').value
        self.min_track_conf = self.get_parameter('min_tracking_confidence').value
        self.debug_mode = self.get_parameter('debug_mode').value
        
        self.mp_pose = mp.solutions.pose
        self.mp_drawing = mp.solutions.drawing_utils
        self.pose = self.mp_pose.Pose(
            static_image_mode=False,
            model_complexity=1,
            smooth_landmarks=True,
            min_detection_confidence=self.min_detect_conf,
            min_tracking_confidence=self.min_track_conf
        )
        
        self.bridge = CvBridge()
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.camera_sub = self.create_subscription(Image, camera_topic, self.camera_callback, qos_profile)
        self.imu_sub = self.create_subscription(Imu, imu_topic, self.imu_callback, qos_profile)
        self.alert_pub = self.create_publisher(String, alert_topic, 10)
        self.fall_confidence_pub = self.create_publisher(Float32, f'{alert_topic}/confidence', 10)
        
        self.pose_history = deque(maxlen=30)
        self.imu_history = deque(maxlen=100)
        self.last_fall_time = 0
        self.fall_cooldown = 5.0
        self.immobility_start_time = None
        
        self.get_logger().info('Fall Detector Node initialized')
    
    def camera_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results = self.pose.process(frame_rgb)
            
            if results.pose_landmarks:
                landmarks = results.pose_landmarks.landmark
                pose_data = self.extract_pose_features(landmarks)
                self.pose_history.append(pose_data)
                is_fall = self.analyze_fall(pose_data, results.pose_landmarks)
                if is_fall:
                    self.publish_fall_alert()
        except Exception as e:
            self.get_logger().error(f'Error in camera callback: {str(e)}')
    
    def imu_callback(self, msg):
        try:
            accel = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
            accel_magnitude = np.linalg.norm(accel)
            self.imu_history.append({
                'accel': accel,
                'accel_magnitude': accel_magnitude,
                'timestamp': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            })
        except Exception as e:
            self.get_logger().error(f'Error in IMU callback: {str(e)}')
    
    def extract_pose_features(self, landmarks):
        features = {}
        NOSE, LEFT_SHOULDER, RIGHT_SHOULDER = 0, 11, 12
        LEFT_ELBOW, RIGHT_ELBOW = 13, 14
        LEFT_HIP, RIGHT_HIP, LEFT_KNEE, RIGHT_KNEE = 23, 24, 25, 26
        
        try:
            head_y = landmarks[NOSE].y
            features['head_y'] = head_y
            shoulder_y = (landmarks[LEFT_SHOULDER].y + landmarks[RIGHT_SHOULDER].y) / 2
            hip_y = (landmarks[LEFT_HIP].y + landmarks[RIGHT_HIP].y) / 2
            features['torso_angle'] = abs(shoulder_y - hip_y)
            features['arms_up'] = landmarks[LEFT_SHOULDER].y > landmarks[LEFT_ELBOW].y or landmarks[RIGHT_SHOULDER].y > landmarks[RIGHT_ELBOW].y
            features['legs_bent'] = landmarks[LEFT_KNEE].y < landmarks[LEFT_HIP].y or landmarks[RIGHT_KNEE].y < landmarks[RIGHT_HIP].y
            features['confidence'] = np.mean([lm.visibility for lm in landmarks])
        except Exception as e:
            self.get_logger().error(f'Error extracting pose features: {str(e)}')
        
        return features
    
    def analyze_fall(self, current_pose, landmarks):
        if 'head_y' not in current_pose or len(self.pose_history) < 5:
            return False
        
        recent_poses = list(self.pose_history)[-5:]
        head_positions = [p.get('head_y', 0.5) for p in recent_poses]
        height_drop = max(head_positions) - min(head_positions)
        
        fall_score = 0.0
        if height_drop > self.height_threshold:
            fall_score += 0.4
        if current_pose.get('legs_bent', False) and current_pose.get('torso_angle', 0) > 0.1:
            fall_score += 0.3
        if self.immobility_start_time is None:
            self.immobility_start_time = time.time()
        time_immobile = time.time() - self.immobility_start_time
        if time_immobile > self.immobility_threshold:
            fall_score += 0.3
        
        confidence_msg = Float32()
        confidence_msg.data = float(min(fall_score, 1.0))
        self.fall_confidence_pub.publish(confidence_msg)
        
        is_fall = fall_score >= self.fall_threshold
        if self.debug_mode and is_fall:
            self.get_logger().info(f'FALL DETECTED! Score: {fall_score:.2f}')
        return is_fall
    
    def publish_fall_alert(self):
        current_time = time.time()
        if current_time - self.last_fall_time > self.fall_cooldown:
            alert_msg = String()
            alert_msg.data = f'FALL ALERT: Person has fallen at {current_time:.2f}'
            self.alert_pub.publish(alert_msg)
            self.last_fall_time = current_time
            self.get_logger().warn('FALL ALERT PUBLISHED!')

def main(args=None):
    rclpy.init(args=args)
    node = FallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

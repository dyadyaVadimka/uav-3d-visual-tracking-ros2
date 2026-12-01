import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
from drone_interfaces.msg import TargetDetection


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector_node')

        self.declare_parameter('camera_topic', '/camera/camera/image_raw')
        self.declare_parameter('depth_topic', '/camera/camera/depth/image_raw')
        self.declare_parameter('model_name', 'yolov8s.pt')
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('target_classes', ['person', 'car', 'snowboard', 'skis'])
        self.declare_parameter('conf_threshold', 0.22)
        self.declare_parameter('max_coast_frames', 5)
        self.declare_parameter('publish_debug_image', True)

        camera_topic = self.get_parameter('camera_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        model_name = self.get_parameter('model_name').value
        self.imgsz = self.get_parameter('imgsz').value
        self.target_classes = self.get_parameter('target_classes').value
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.max_coast_frames = self.get_parameter('max_coast_frames').value
        self.publish_debug = self.get_parameter('publish_debug_image').value

        models_dir = os.path.expanduser('~/drone_ws/models')
        os.makedirs(models_dir, exist_ok=True)
        pt_path = os.path.join(models_dir, model_name)
        self.model = YOLO(pt_path)

        self.latest_depth = None
        self.has_prev_target = False
        self.prev_err_x = 0.0
        self.last_selected = None
        self.coast_counter = 0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.bridge = CvBridge()
        self.sub_image = self.create_subscription(
            Image, camera_topic, self.image_callback, sensor_qos
        )
        self.sub_depth = self.create_subscription(
            Image, depth_topic, self.depth_callback, sensor_qos
        )
        self.pub_detection = self.create_publisher(
            TargetDetection, '/perception/target_detection', 10
        )
        self.pub_debug = self.create_publisher(
            Image, '/perception/debug_image', 10
        )

        self.get_logger().info(
            f'3D RGB-D DetectorNode ({model_name}, imgsz={self.imgsz}, coast={self.max_coast_frames}) initialized.'
        )

    def depth_callback(self, msg: Image):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        except Exception as e:
            self.get_logger().error(f'Depth CvBridge error: {e}')

    def _estimate_target_distance(self, box_xyxy, img_w: int, img_h: int):
        if self.latest_depth is None:
            return False, 0.0

        dh, dw = self.latest_depth.shape[:2]
        sx, sy = dw / float(img_w), dh / float(img_h)
        x1, y1, x2, y2 = box_xyxy

        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        rw, rh = (x2 - x1) * 0.2, (y2 - y1) * 0.2

        u1, u2 = max(0, int((cx - rw) * sx)), min(dw, int((cx + rw) * sx) + 1)
        v1, v2 = max(0, int((cy - rh) * sy)), min(dh, int((cy + rh) * sy) + 1)

        roi = self.latest_depth[v1:v2, u1:u2]
        valid = roi[np.isfinite(roi) & (roi > 0.3) & (roi < 80.0)]
        if valid.size == 0:
            return False, 0.0

        return True, float(np.median(valid))

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'CvBridge error: {e}')
            return

        h, w, _ = frame.shape
        frame_area = float(w * h)

        results = self.model.predict(
            source=frame,
            imgsz=self.imgsz,
            conf=self.conf_threshold,
            device=0,
            verbose=False
        )

        candidates = []
        for r in results:
            if r.boxes is None:
                continue
            boxes_xyxy = r.boxes.xyxy.cpu().numpy()
            cls_ids = r.boxes.cls.int().cpu().tolist()
            confs = r.boxes.conf.cpu().tolist()

            for box, cid, conf in zip(boxes_xyxy, cls_ids, confs):
                cls_name = self.model.names[cid]
                if cls_name in self.target_classes:
                    x1, y1, x2, y2 = box
                    cx = (x1 + x2) / 2.0
                    err_x = float((cx - w / 2.0) / (w / 2.0))
                    has_d, dist_m = self._estimate_target_distance(box, w, h)
                    candidates.append({
                        'class': cls_name,
                        'conf': conf,
                        'box': box,
                        'err_x': err_x,
                        'has_depth': has_d,
                        'distance_m': dist_m
                    })

        selected = None
        is_coasting = False

        if len(candidates) > 0:
            if self.has_prev_target:
                selected = min(candidates, key=lambda c: abs(c['err_x'] - self.prev_err_x))
            else:
                selected = max(candidates, key=lambda c: c['conf'])
            self.has_prev_target = True
            self.prev_err_x = selected['err_x']
            self.last_selected = selected
            self.coast_counter = 0
        elif self.last_selected is not None and self.coast_counter < self.max_coast_frames:
            # Инерционное удержание цели при кратковременном перекрытии (снежная пыль/блик)
            selected = self.last_selected
            is_coasting = True
            self.coast_counter += 1
        else:
            self.has_prev_target = False
            self.last_selected = None
            self.coast_counter = 0

        det_msg = TargetDetection()
        det_msg.header = msg.header
        det_msg.detected = False
        det_msg.track_id = 1 if selected is not None else -1
        det_msg.has_depth = False
        det_msg.distance_m = 0.0

        if selected is not None:
            x1, y1, x2, y2 = selected['box']
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            box_area = (x2 - x1) * (y2 - y1)

            det_msg.detected = True
            det_msg.class_name = selected['class']
            det_msg.confidence = float(selected['conf'])
            det_msg.error_x = selected['err_x']
            det_msg.error_y = float((cy - h / 2.0) / (h / 2.0))
            det_msg.area_ratio = float(box_area / frame_area)
            det_msg.has_depth = selected['has_depth']
            det_msg.distance_m = selected['distance_m']

        self.pub_detection.publish(det_msg)

        if self.publish_debug:
            if is_coasting and selected is not None:
                x1, y1, x2, y2 = map(int, selected['box'])
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 215, 255), 2)
                cv2.putText(frame, f"COASTING {selected['class']}", (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 215, 255), 2)
            else:
                for c in candidates:
                    x1, y1, x2, y2 = map(int, c['box'])
                    is_active = (selected is not None and c is selected)
                    color = (0, 255, 0) if is_active else (180, 180, 180)
                    thickness = 3 if is_active else 1
                    prefix = 'TARGET ' if is_active else ''
                    dist_str = f" {c['distance_m']:.1f}m" if c['has_depth'] else ''
                    label = f"{prefix}{c['class']} {c['conf']:.2f}{dist_str}"

                    cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
                    cv2.putText(frame, label, (x1, max(20, y1 - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

            cv2.drawMarker(frame, (w // 2, h // 2), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
            debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            debug_msg.header = msg.header
            self.pub_debug.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
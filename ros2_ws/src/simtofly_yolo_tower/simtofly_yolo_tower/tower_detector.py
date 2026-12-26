import json
import threading
from pathlib import Path

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ultralytics import YOLO


DEFAULT_TOPIC = ('/world/iris_runway/model/iris_with_gimbal/model/gimbal/'
                 'link/pitch_link/sensor/camera/image')


class TowerDetector(Node):
    """YOLO detector with a latest-frame-only asynchronous inference worker."""

    def __init__(self):
        super().__init__('tower_detector')
        default_model = str(
            Path(get_package_share_directory('simtofly_yolo_tower'))
            / 'models' / 'tic_small.pt'
        )
        self.declare_parameter('image_topic', DEFAULT_TOPIC)
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('confidence', 0.35)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('target_class', 'Tower')
        self.declare_parameter('device', '')
        self.declare_parameter('publish_all_classes', False)
        self.declare_parameter('enabled_classes', 'Tower,Insulator,Conductor')

        topic = self.get_parameter('image_topic').value
        model_path = self.get_parameter('model_path').value
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.device = str(self.get_parameter('device').value).strip()
        self.all_classes = bool(self.get_parameter('publish_all_classes').value)
        if not Path(model_path).is_file():
            raise FileNotFoundError(f'Model not found: {model_path}')

        self.get_logger().info(f'Loading TIC model: {model_path}')
        self.model = YOLO(model_path)
        self.names = self.model.names
        self.name_by_id = {
            int(i): str(n)
            for i, n in (
                self.names.items()
                if isinstance(self.names, dict)
                else enumerate(self.names)
            )
        }
        self.enabled_class_ids = set()
        self._apply_enabled_classes(
            str(self.get_parameter('enabled_classes').value),
            log=False,
        )
        self.add_on_set_parameters_callback(self._parameters_changed)

        self.pub_image = self.create_publisher(
            Image, '/simtofly_yolo_tower/annotated', 10
        )
        self.pub_json = self.create_publisher(
            String, '/simtofly_yolo_tower/detections', 10
        )

        # The ROS subscription callback only converts and replaces one pending
        # frame. A separate worker performs inference. If YOLO is busy, newer
        # frames overwrite the pending slot instead of accumulating a backlog.
        self._frame_condition = threading.Condition()
        self._pending_frame = None
        self._worker_stop = False
        self._overwritten_frames = 0
        self._worker = threading.Thread(
            target=self._inference_worker,
            name='simtofly-yolo-latest-frame',
            daemon=True,
        )
        self._worker.start()

        self.sub = self.create_subscription(
            Image, topic, self.callback, qos_profile_sensor_data
        )
        self.get_logger().info(f'Model classes: {self.names}')
        self.get_logger().info(
            f'Enabled classes: {self._enabled_names()} '
            f'(IDs {sorted(self.enabled_class_ids)})'
        )
        self.get_logger().info(f'Subscribing: {topic}')
        self.get_logger().info(
            'Publishing /simtofly_yolo_tower/annotated and '
            '/simtofly_yolo_tower/detections'
        )
        self.get_logger().info(
            'YOLO inference uses an asynchronous latest-frame-only worker.'
        )

    @staticmethod
    def _norm(name):
        return str(name).strip().lower().replace('_', ' ').replace('-', ' ')

    def _apply_enabled_classes(self, value, log=True):
        requested = [x.strip() for x in str(value).split(',') if x.strip()]
        aliases = {
            'towers': 'tower',
            'power tower': 'tower',
            'transmission tower': 'tower',
            'insulators': 'insulator',
            'conductors': 'conductor',
        }
        if any(x.lower() == 'all' for x in requested):
            ids = set(self.name_by_id)
        else:
            wanted = {
                aliases.get(self._norm(x), self._norm(x))
                for x in requested
            }
            ids = {
                cid for cid, name in self.name_by_id.items()
                if aliases.get(self._norm(name), self._norm(name)) in wanted
            }
        self.enabled_class_ids = ids
        if log:
            self.get_logger().info(
                f'Updated enabled classes: {self._enabled_names()} '
                f'(IDs {sorted(ids)})'
            )

    def _enabled_names(self):
        return [
            self.name_by_id[i]
            for i in sorted(self.enabled_class_ids)
            if i in self.name_by_id
        ]

    def _parameters_changed(self, params):
        for param in params:
            if param.name == 'enabled_classes':
                if not isinstance(param.value, str):
                    return SetParametersResult(
                        successful=False,
                        reason='enabled_classes must be a comma-separated string',
                    )
                self._apply_enabled_classes(param.value)
        return SetParametersResult(successful=True)

    @staticmethod
    def ros_image_to_bgr(msg):
        encoding = msg.encoding.lower()
        channels_by_encoding = {
            'rgb8': 3,
            'bgr8': 3,
            'rgba8': 4,
            'bgra8': 4,
            'mono8': 1,
        }
        if encoding not in channels_by_encoding:
            raise ValueError(f'Unsupported ROS image encoding: {msg.encoding}')
        channels = channels_by_encoding[encoding]
        row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = row[:, :msg.width * channels]
        if channels == 1:
            return cv2.cvtColor(
                pixels.reshape(msg.height, msg.width),
                cv2.COLOR_GRAY2BGR,
            )
        image = pixels.reshape(msg.height, msg.width, channels)
        if encoding == 'rgb8':
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        if encoding == 'rgba8':
            return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        if encoding == 'bgra8':
            return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        return image.copy()

    def callback(self, msg):
        """Fast subscription callback: keep only the newest pending RGB frame."""
        try:
            frame = self.ros_image_to_bgr(msg)
            with self._frame_condition:
                if self._pending_frame is not None:
                    self._overwritten_frames += 1
                self._pending_frame = (frame, msg.header)
                self._frame_condition.notify()
        except Exception as exc:
            self.get_logger().error(
                f'RGB frame handoff failed: {type(exc).__name__}: {exc}'
            )

    def _inference_worker(self):
        while True:
            with self._frame_condition:
                while self._pending_frame is None and not self._worker_stop:
                    self._frame_condition.wait()
                if self._worker_stop:
                    return
                frame, header = self._pending_frame
                self._pending_frame = None

            try:
                self._process_frame(frame, header)
            except Exception as exc:
                self.get_logger().error(
                    f'YOLO inference failed: {type(exc).__name__}: {exc}'
                )

    def _process_frame(self, frame, header):
        detections = []
        if self.enabled_class_ids:
            args = {
                'source': frame,
                'conf': self.confidence,
                'imgsz': self.image_size,
                'verbose': False,
                'classes': sorted(self.enabled_class_ids),
            }
            if self.device:
                args['device'] = self.device
            result = self.model.predict(**args)[0]
            annotated = result.plot()
            if result.boxes is not None:
                for box in result.boxes:
                    coords = [
                        int(v)
                        for v in box.xyxy[0].detach().cpu().tolist()
                    ]
                    cid = int(box.cls[0].detach().cpu().item())
                    cname = self.name_by_id.get(cid, str(cid))
                    x1, y1, x2, y2 = coords
                    detections.append({
                        'class_id': cid,
                        'class_name': cname,
                        'confidence': round(
                            float(box.conf[0].detach().cpu().item()), 5
                        ),
                        'bbox_xyxy': coords,
                        'center_pixel': [
                            (x1 + x2) // 2,
                            (y1 + y2) // 2,
                        ],
                    })
        else:
            # All checkboxes are off: do not run YOLO inference at all.
            annotated = frame.copy()

        payload = {
            'stamp': {
                'sec': int(header.stamp.sec),
                'nanosec': int(header.stamp.nanosec),
            },
            'frame_id': header.frame_id,
            'image_width': int(frame.shape[1]),
            'image_height': int(frame.shape[0]),
            'count': len(detections),
            'detections': detections,
            # Publish the complete model class map so the dashboard can offer
            # a correct class-ID selector without hard-coding model metadata.
            'class_names': {
                str(class_id): class_name
                for class_id, class_name in self.name_by_id.items()
            },
            'enabled_classes': self._enabled_names(),
        }

        out = Image()
        out.header = header
        out.height, out.width = annotated.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = int(out.width * 3)
        out.data = annotated.tobytes()
        self.pub_image.publish(out)

        text = String()
        text.data = json.dumps(payload)
        self.pub_json.publish(text)

    def destroy_node(self):
        with self._frame_condition:
            self._worker_stop = True
            self._pending_frame = None
            self._frame_condition.notify_all()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TowerDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

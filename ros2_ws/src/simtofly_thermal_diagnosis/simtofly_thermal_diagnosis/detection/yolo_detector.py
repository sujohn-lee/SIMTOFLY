from pathlib import Path
import cv2

class YOLODetector:
    """Optional RGB detector loading a user-selected Ultralytics .pt model."""
    def __init__(self, weights_path, confidence=0.5, iou=0.45, device=None):
        path = Path(weights_path).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {path}")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("confidence must be between 0 and 1")
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError("Install Ultralytics to enable RGB YOLO detection") from exc
        self.model = YOLO(str(path))
        self.confidence,self.iou,self.device = float(confidence),float(iou),device

    def detect(self, image_bgr):
        if image_bgr is None or image_bgr.ndim != 3 or image_bgr.shape[2] != 3:
            raise ValueError("Expected an OpenCV BGR image with 3 channels")
        args = {"source":image_bgr,"conf":self.confidence,"iou":self.iou,"verbose":False}
        if self.device:
            args["device"] = self.device
        result = self.model.predict(**args)[0]
        detections = []
        if result.boxes is not None:
            for box in result.boxes:
                cid = int(box.cls[0].detach().cpu().item())
                names = self.model.names
                name = names[cid] if isinstance(names,dict) else names[cid]
                detections.append({"class_id":cid,"class_name":str(name),
                    "confidence":float(box.conf[0].detach().cpu().item()),
                    "bbox_xyxy":[int(v) for v in box.xyxy[0].detach().cpu().tolist()]})
        return cv2.cvtColor(result.plot(),cv2.COLOR_BGR2RGB),detections

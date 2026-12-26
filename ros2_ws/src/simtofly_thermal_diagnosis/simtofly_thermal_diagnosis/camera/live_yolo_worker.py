"""Latest-frame-only YOLO worker for the physical RGB camera."""
import threading
import time


class PhysicalYoloWorker:
    """Runs YOLO off the UI thread and never queues stale RGB frames."""

    def __init__(self, camera_pair, model_path, enabled_classes="Tower,Insulator,Conductor", confidence=0.35, image_size=640, device=""):
        self.camera_pair = camera_pair
        self.model_path = str(model_path)
        self.enabled_classes = str(enabled_classes)
        self.confidence = float(confidence)
        self.image_size = int(image_size)
        self.device = str(device).strip()
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._latest = {"detections": None, "annotated_bgr": None}
        self._last_index = -1
        self.error = None

    @staticmethod
    def _norm(value):
        return str(value).strip().lower().replace("_", " ").replace("-", " ")

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return self
        if not self.camera_pair.is_open:
            raise RuntimeError("Open both physical cameras before starting YOLO.")
        from ultralytics import YOLO
        self.model = YOLO(self.model_path)
        names = self.model.names
        self.names = {int(k): str(v) for k, v in (names.items() if isinstance(names, dict) else enumerate(names))}
        aliases = {"towers": "tower", "transmission tower": "tower", "power tower": "tower", "insulators": "insulator", "conductors": "conductor"}
        requested = [x.strip() for x in self.enabled_classes.split(",") if x.strip()]
        if any(x.lower() == "all" for x in requested):
            self.class_ids = sorted(self.names)
        else:
            wanted = {aliases.get(self._norm(x), self._norm(x)) for x in requested}
            self.class_ids = sorted(cid for cid, name in self.names.items() if aliases.get(self._norm(name), self._norm(name)) in wanted)
        if not self.class_ids:
            raise ValueError("No requested class names match model classes: " + str(self.names))
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="simtofly-physical-yolo", daemon=True)
        self._thread.start()
        return self

    def _run(self):
        while not self._stop.is_set():
            latest = self.camera_pair.latest_rgb()
            if latest is None or int(latest["index"]) == self._last_index:
                self._stop.wait(0.005)
                continue
            self._last_index = int(latest["index"])
            try:
                args = {"source": latest["frame"], "conf": self.confidence, "imgsz": self.image_size, "verbose": False, "classes": self.class_ids}
                if self.device:
                    args["device"] = self.device
                inference_started = time.monotonic()
                result = self.model.predict(**args)[0]
                inference_completed = time.monotonic()
                annotated = result.plot()
                postprocess_started = time.monotonic()
                detections = []
                if result.boxes is not None:
                    for box in result.boxes:
                        bbox = [int(v) for v in box.xyxy[0].detach().cpu().tolist()]
                        cid = int(box.cls[0].detach().cpu().item())
                        detections.append({"class_id": cid, "class_name": self.names.get(cid, str(cid)), "confidence": round(float(box.conf[0].detach().cpu().item()), 5), "bbox_xyxy": bbox})
                payload = {
                    "capture_monotonic": float(latest["timestamp"]),
                    "inference_started_monotonic": inference_started,
                    "inference_completed_monotonic": inference_completed,
                    "yolo_inference_ms": (inference_completed - inference_started) * 1000.0,
                    "postprocess_ms": (time.monotonic() - postprocess_started) * 1000.0,
                    "frame_index": int(latest["index"]),
                    "image_width": int(latest["frame"].shape[1]),
                    "image_height": int(latest["frame"].shape[0]),
                    "count": len(detections),
                    "detections": detections,
                    "class_names": {str(k): v for k, v in self.names.items()},
                    "enabled_classes": [self.names[k] for k in self.class_ids],
                }
                with self._lock:
                    self._latest = {"detections": payload, "annotated_bgr": annotated}
                    self.error = None
            except Exception as exc:
                with self._lock:
                    self.error = type(exc).__name__ + ": " + str(exc)
                self._stop.wait(0.02)

    def snapshot(self):
        with self._lock:
            return dict(self._latest)

    def close(self):
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._thread = None

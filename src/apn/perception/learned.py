"""Adapters for learned object detectors without hard-coupling the core package.

The Ultralytics adapter is optional. It accepts image paths or RGB arrays and
normalizes model output into APN Detection records.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from apn.perception.detector import Detection


class UltralyticsDetector:
    """Run an Ultralytics YOLO model through its public predict interface."""

    def __init__(self, weights: str, *, confidence: float = 0.25, device: str | None = None) -> None:
        if not 0.0 < confidence <= 1.0:
            raise ValueError("confidence must be in (0, 1]")
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "Ultralytics is optional. Install it with: pip install '.[learned]'"
            ) from exc
        self.model = YOLO(weights)
        self.confidence = confidence
        self.device = device

    def detect(self, image: str | Path | Any) -> list[Detection]:
        results = self.model.predict(
            source=str(image) if isinstance(image, Path) else image,
            conf=self.confidence,
            device=self.device,
            verbose=False,
        )
        detections: list[Detection] = []
        for result in results:
            boxes = getattr(result, "boxes", None)
            if boxes is None:
                continue
            names = getattr(result, "names", {})
            for box in boxes:
                xyxy = box.xyxy[0].tolist()
                confidence = float(box.conf[0])
                class_id = int(box.cls[0])
                detections.append(
                    Detection(
                        centroid_x=(float(xyxy[0]) + float(xyxy[2])) / 2,
                        centroid_y=(float(xyxy[1]) + float(xyxy[3])) / 2,
                        bbox=tuple(int(round(v)) for v in xyxy),
                        confidence=confidence,
                        class_name=str(names.get(class_id, class_id)),
                    )
                )
        return detections

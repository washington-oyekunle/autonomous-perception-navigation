"""Dependency-free colour segmentation detector for synthetic camera frames."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from apn.perception.camera import ImageFrame


@dataclass(frozen=True, slots=True)
class Detection:
    centroid_x: float
    centroid_y: float
    bbox: tuple[int, int, int, int]
    confidence: float
    class_name: str = "red_landmark"


class ColourBlobDetector:
    """Find connected red regions and report their image-space geometry."""

    def __init__(self, min_area: int = 3, red_margin: int = 70) -> None:
        if min_area < 1 or red_margin < 0:
            raise ValueError("min_area must be positive and red_margin non-negative")
        self.min_area = min_area
        self.red_margin = red_margin

    def detect(self, frame: ImageFrame) -> list[Detection]:
        height, width = frame.height, frame.width
        mask = [
            [
                r > 150 and r - max(g, b) >= self.red_margin
                for r, g, b in row
            ]
            for row in frame.pixels
        ]
        visited: set[tuple[int, int]] = set()
        detections: list[Detection] = []
        for y in range(height):
            for x in range(width):
                if not mask[y][x] or (x, y) in visited:
                    continue
                queue = deque([(x, y)])
                visited.add((x, y))
                points: list[tuple[int, int]] = []
                while queue:
                    px, py = queue.popleft()
                    points.append((px, py))
                    for nx, ny in ((px - 1, py), (px + 1, py), (px, py - 1), (px, py + 1)):
                        if 0 <= nx < width and 0 <= ny < height and mask[ny][nx] and (nx, ny) not in visited:
                            visited.add((nx, ny))
                            queue.append((nx, ny))
                if len(points) < self.min_area:
                    continue
                xs, ys = [p[0] for p in points], [p[1] for p in points]
                detections.append(
                    Detection(
                        centroid_x=sum(xs) / len(xs),
                        centroid_y=sum(ys) / len(ys),
                        bbox=(min(xs), min(ys), max(xs), max(ys)),
                        confidence=min(1.0, len(points) / 20.0),
                    )
                )
        return detections

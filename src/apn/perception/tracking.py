"""Greedy nearest-neighbour multi-object tracking in image coordinates."""
from __future__ import annotations

from dataclasses import dataclass

from apn.perception.detector import Detection


@dataclass(frozen=True, slots=True)
class Track:
    track_id: int
    x: float
    y: float
    velocity_x: float
    velocity_y: float
    age: int
    missed: int
    confidence: float


@dataclass
class MultiObjectTracker:
    association_distance: float = 35.0
    max_missed: int = 3
    _tracks: dict[int, Track] | None = None
    _next_id: int = 1

    def __post_init__(self) -> None:
        if self.association_distance <= 0 or self.max_missed < 0:
            raise ValueError("Invalid tracker configuration")
        if self._tracks is None:
            self._tracks = {}

    @property
    def tracks(self) -> tuple[Track, ...]:
        return tuple(sorted(self._tracks.values(), key=lambda track: track.track_id))

    def update(self, detections: list[Detection]) -> tuple[Track, ...]:
        assert self._tracks is not None
        unmatched = set(range(len(detections)))
        updated: dict[int, Track] = {}
        candidates = sorted(
            (
                ((track.x - detection.centroid_x) ** 2 + (track.y - detection.centroid_y) ** 2,
                 track_id, index)
                for track_id, track in self._tracks.items()
                for index, detection in enumerate(detections)
            )
        )
        matched_tracks: set[int] = set()
        for distance_sq, track_id, index in candidates:
            if distance_sq > self.association_distance**2:
                break
            if track_id in matched_tracks or index not in unmatched:
                continue
            old = self._tracks[track_id]
            detection = detections[index]
            updated[track_id] = Track(
                track_id, detection.centroid_x, detection.centroid_y,
                detection.centroid_x - old.x, detection.centroid_y - old.y,
                old.age + 1, 0, detection.confidence,
            )
            matched_tracks.add(track_id)
            unmatched.remove(index)

        for track_id, old in self._tracks.items():
            if track_id not in matched_tracks and old.missed < self.max_missed:
                updated[track_id] = Track(
                    old.track_id, old.x, old.y, old.velocity_x, old.velocity_y,
                    old.age + 1, old.missed + 1, old.confidence * 0.8,
                )

        for index in sorted(unmatched):
            detection = detections[index]
            track_id = self._next_id
            self._next_id += 1
            updated[track_id] = Track(
                track_id, detection.centroid_x, detection.centroid_y,
                0.0, 0.0, 1, 0, detection.confidence,
            )
        self._tracks = updated
        return self.tracks

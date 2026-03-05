from __future__ import annotations

from typing import Iterable, List, Tuple

from common import Detection


class RuleBasedObjectDetector:
    """Marks any high-intensity return as an object candidate."""

    def detect(self, sensor_points: Iterable[Tuple[float, float, float]]) -> List[Detection]:
        detections: List[Detection] = []
        for x, y, intensity in sensor_points:
            if intensity > 0.6:
                detections.append(Detection(kind="obstacle", position=(x, y)))
        return detections

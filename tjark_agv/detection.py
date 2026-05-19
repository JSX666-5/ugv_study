import json
from dataclasses import dataclass, field, asdict
from typing import List


@dataclass
class DetectedPerson:
    """Detection or track of a single person."""
    id: int = -1
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    covariance: List[float] = field(default_factory=lambda: [0.1, 0.0, 0.0, 0.1])
    confidence: float = 1.0
    is_tracked: bool = False

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        return cls(**d)


@dataclass
class DetectedPersonArray:
    """Array of person detections with timestamp."""
    timestamp: float = 0.0
    frame_id: str = 'odom'
    persons: List[DetectedPerson] = field(default_factory=list)

    def to_dict(self):
        return {
            'timestamp': self.timestamp,
            'frame_id': self.frame_id,
            'persons': [p.to_dict() for p in self.persons],
        }

    def to_json(self):
        return json.dumps(self.to_dict())

    @classmethod
    def from_json(cls, s):
        d = json.loads(s)
        arr = cls(
            timestamp=d.get('timestamp', 0.0),
            frame_id=d.get('frame_id', 'odom'),
        )
        arr.persons = [DetectedPerson.from_dict(p) for p in d.get('persons', [])]
        return arr


def serialize_persons(persons: List[DetectedPerson], timestamp: float = 0.0, frame_id: str = 'odom') -> str:
    arr = DetectedPersonArray(timestamp=timestamp, frame_id=frame_id, persons=persons)
    return arr.to_json()


def deserialize_persons(s: str) -> DetectedPersonArray:
    return DetectedPersonArray.from_json(s)

from typing import Literal
from superpoint.superpoint_detector import SuperpointDetector
from silk_detector import SiLKDetector
from r2d2_detector import R2D2Detector


def get_detector(name: Literal["Superpoint", "SiLK", "R2D2"]):
    if name == "Superpoint":
        return SuperpointDetector()
    elif name == "R2D2":
        return R2D2Detector()
    elif name == "SiLK":
        return SiLKDetector()
    else:
        raise RuntimeError(f"Invalid detector name '{name}'")

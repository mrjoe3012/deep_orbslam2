from pydantic import BaseModel
from typing import Literal

class SelectRequest(BaseModel):
    type: Literal['select_detector']
    detector_name: Literal['SiLK', 'Superpoint', 'R2D2']

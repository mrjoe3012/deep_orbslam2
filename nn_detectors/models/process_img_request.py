from pydantic import BaseModel, PositiveInt
from typing import Literal

class ProcessImgRequest(BaseModel):
    type: Literal['process_image']
    width: PositiveInt
    height: PositiveInt

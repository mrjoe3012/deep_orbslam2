from pydantic import BaseModel
from typing import Literal

class ShutdownRequest(BaseModel):
    type: Literal['shutdown_server']

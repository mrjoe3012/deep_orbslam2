from pydantic import Field, BaseModel
from typing import Union, Annotated
from .select_request import SelectRequest
from .process_img_request import ProcessImgRequest
from .shutdown_request import ShutdownRequest
 
class Request(BaseModel):
    request: Union[SelectRequest, ProcessImgRequest, ShutdownRequest] \
        = Field(discriminator="type")

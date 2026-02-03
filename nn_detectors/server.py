"""
zmq server which receives messages of the format
<metadata> <body>

The metadata is a JSON string representing an
    instance of the Reqeust object.

The following are the available request functions:
  - select_detector -> choose a detector and initialize it
  - process_image -> find keypoints and descriptors in an img and return
    them
        * body for this contains 3*width*height uint_8 values where width and height are
          specified in the request metadata. Data is stored in row-major order.
  - shutdown_server -> shutdown the server process

Replies are composed of a multipart message:
<status (integer, 0:success,!=0:failure)> <body>
In the case of a failure, the body contains an error message.
    Otherwise, the body is structured depending on the request.


Body structure for select detector response:
    one frame:
        - 32 bit unsigned integer (dl) (descriptor length)

Body structure for shutdown server response:
    No body, if successful

Body structure for process image response:
    3 frames:
        - 32 bit unsigned integer (n) (number of features)
        - 3*n 32 bit floats (x, y, score)
        - dl * n 32 bit floats (descriptors)
"""

import zmq
from models.request import Request
from models.select_request import SelectRequest
from models.process_img_request import ProcessImgRequest
import json
import struct
from pydantic import ValidationError
from silk_detector import SiLKDetector
from superpoint.superpoint_detector import SuperpointDetector
import numpy as np
from detector_factory import get_detector


class Server:
    def __init__(self, socket_name: str = "orbslam2_nn_detectors"):
        self._context = zmq.Context()
        self._shutdown = False
        self._socket = self._context.socket(zmq.REP)
        self._socket_name = socket_name
        self._request_handlers = {
            "select_detector": self._select_detector,
            "process_image": self._process_image,
            "shutdown_server": self._shutdown_server,
        }
        self._detector = None

    def _send_error(self, message: str = "", code: int = 1) -> None:
        frames = [
            struct.pack("=I", code),  # return code
            message.encode("ascii") + b"\0",  # message
        ]
        self._socket.send_multipart(frames, copy=False)

    def _select_detector(self, request: SelectRequest):
        try:
            self._detector = get_detector(request.detector_name)
        except RuntimeError:
            self._send_error(f"Unknown detector '{request.detector_name}'")
            return
        self._socket.send_multipart(
            [struct.pack("=I", 0), struct.pack("=I", self._detector.descriptor_length)]
        )

    def _process_image(self, request: ProcessImgRequest, img_frame):
        if self._detector is None:
            self._send_error("No detector has been selected!")
            print("Client called process image before selecting a detector")
            return
        img = np.frombuffer(img_frame.buffer, dtype=np.uint8).reshape(
            request.height, request.width, 3
        )
        kp, score, des = self._detector(img)
        n_features = len(kp)
        kps = np.ascontiguousarray(
            np.concatenate(
                [
                    kp.astype(np.float32),
                    score[..., None].astype(np.float32),
                ],
                axis=1,
            )
        )
        des = np.ascontiguousarray(des.astype(np.float32))
        des_sort = des[np.argsort(-score)]
        print(f"First descriptor: {des_sort[0, :10]} {des.shape=} {des.dtype}")
        self._socket.send_multipart(
            [struct.pack("=I", 0), struct.pack("=I", n_features), kps.data, des.data]
        )

    def _shutdown_server(self, request):
        self._shutdown = True
        print("Shutdown request received. Sending reply.")
        self._socket.send_multipart([struct.pack("=I", 0)])
        print("Shutting down...")

    def run(self) -> None:
        print("Listening for requests...")
        pathname = f"ipc://{self._socket_name}"
        self._socket.bind(pathname)
        print(f"Opening socket on '{pathname}'")
        while not self._shutdown:
            print("-" * 32)
            msg_frames = self._socket.recv_multipart(copy=False)
            print("Received request.")
            metadata_frame = msg_frames[0]
            try:
                metadata_dict = json.loads(metadata_frame.bytes.rstrip(b"\0"))
            except json.JSONDecodeError:
                self._send_error("Unable to parse metadata JSON")
                print("Failed to decode metadata json.")
                continue
            try:
                metadata = Request.model_validate(metadata_dict).request
            except ValidationError as e:
                self._send_error(f"Unable to validate metadata JSON. Error: {str(e)}")
                print("Failed to validate metadata JSON")
                continue
            print(f"Message metadata: {metadata}")
            self._request_handlers[metadata.type](metadata, *msg_frames[1:])
        self._socket.close()

"""
just a temporary script for testing the server
"""
import struct
import zmq
import cv2
import numpy as np

context = zmq.Context()
socket = context.socket(zmq.REQ)
socket.connect('ipc://orbslam2_nn_detectors')
print("Connected")
socket.send_multipart([
    '{"request" : {"type" : "select_detector", "detector_name" : "SiLK"}}'.encode('ascii')
])
print("Message sent")
reply = socket.recv_multipart(copy=False)
print("Reply received")
code = struct.unpack('=I', reply[0].bytes)[0]
message = None
descriptor_length = None
if code != 0:
    message = reply[1].bytes[:-1].decode('ascii')
else:
    descriptor_length = struct.unpack('=I', reply[1].bytes)[0]
print(f'{code=} {message=}')
print(f'{descriptor_length=}')

img_path = '/kitti/sequences/07/image_2/000001.png'
img = cv2.imread(img_path, cv2.IMREAD_COLOR)
assert img is not None
width, height = img.shape[:2][::-1]
print(f'{img.dtype=}')

socket.send_multipart([
    f'{{"request" : {{"type" : "process_image", "width" : {width}, "height" : {height}}}}}'.encode('ascii'),
    img.data
])
reply = socket.recv_multipart(copy=False)
code = struct.unpack('=I', reply[0].bytes)[0]
print(f'{code=}')
if code != 0:
    message = reply[1].bytes[:-1].decode('ascii')
else:
    n_features = struct.unpack('=I', reply[1].bytes)[0]
    print(f'{n_features=}')
    kps = np.frombuffer(reply[2].buffer, dtype=np.float32).reshape(n_features, 3)
    des = np.frombuffer(reply[3].buffer, dtype=np.float32).reshape(n_features, descriptor_length)
    print(f'{kps.shape=} {des.shape=}')
print(f"{message=}")

socket.send_multipart([
    f'{{"request" : {{"type" : "shutdown_server"}}}}'.encode('ascii')
])
reply = socket.recv_multipart(copy=False)
code = struct.unpack('=I', reply[0].bytes)
if code != 0:
    message = reply[1].bytes[:-1].decode('ascii')
    print(f'{message}')
print(f'{code=}')


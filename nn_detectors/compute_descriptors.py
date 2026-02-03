from argparse import ArgumentParser
import os.path as path
import os
import cv2
from superpoint.superpoint_detector import SuperpointDetector
from silk_detector import SiLKDetector
import struct
import numpy as np
from tqdm import tqdm
from detector_factory import get_detector


def main():
    parser = ArgumentParser()
    parser.add_argument('paths', nargs='+')
    parser.add_argument('--output', required=True)
    parser.add_argument('--batch-size', required=False, default=1, type=int)
    parser.add_argument('--alg', required=False, default='SiLK')
    parser.add_argument('--nfeatures', required=False, default=20)
    args = parser.parse_args()
    img_paths = []
    for p in args.paths:
        if path.isdir(p):
            for filename in os.listdir(p):
                filename_path = path.join(p, filename)
                if path.isfile(filename_path):
                    img_paths.append(filename_path)
        elif path.isfile(p):
            img_paths.append(p)
    print(f"Computing descriptors for {len(img_paths)} images with batch size of {args.batch_size}")

    batch = []
    prev_size = None
    detector = get_detector(args.alg)
    all_des = []
    for i in tqdm(range(len(img_paths))):
        # batch can be nonempty at end of loop
        # i dont care
        img = cv2.imread(img_paths[i], cv2.IMREAD_COLOR)
        img_shape = img.shape if img is not None else None
        if len(batch) == args.batch_size or (prev_size is not None and img_shape != prev_size):
            kp, scores, des = detector(batch, batch=True)
            for i, x in enumerate(des):
                indices = np.argsort(-scores[i]).flatten()[:args.nfeatures]
                x = x.reshape(-1, detector.descriptor_length)
                all_des.append(x[indices]) 
            batch.clear()
        if img is None:
            print(f"Failed to read {img_paths}")
        else:
            batch.append(img)
            prev_size = img.shape
    total_des = 0
    with open(args.output, 'wb') as f:
        f.write(struct.pack('=I', detector.descriptor_length))
        for bag_of_des in all_des:
            f.write(struct.pack('=I', len(bag_of_des)))
            bag_of_des = np.ascontiguousarray(bag_of_des)
            total_des += len(bag_of_des)
            f.write(bag_of_des.tobytes())
    print(f"{total_des} descriptors saved!")


if __name__ == '__main__':
    main()

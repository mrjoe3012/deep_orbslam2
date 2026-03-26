from argparse import ArgumentParser
from functools import partial
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")  # headless
import matplotlib.pyplot as plt

from detector_factory import get_detector


def cv_det(img, name, nfeatures):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    if name == 'ORB':
        det = cv2.ORB.create(nfeatures=nfeatures)
    elif name == 'SIFT':
        det = cv2.SIFT.create(nfeatures=nfeatures)
    else:
        raise ValueError(name)

    kp, des = det.detectAndCompute(gray, None)

    # sort by response (descending)
    kp = sorted(kp, key=lambda k: k.response, reverse=True)

    kps = np.array([k.pt for k in kp], dtype=np.float32)
    return kps, None, None


def build_heatmap(image_shape, points, sigma=15):
    H, W = image_shape[:2]
    heatmap = np.zeros((H, W), dtype=np.float32)

    for x, y in points:
        xi, yi = int(x), int(y)
        if 0 <= xi < W and 0 <= yi < H:
            heatmap[yi, xi] += 1.0

    heatmap = cv2.GaussianBlur(
        heatmap,
        ksize=(0, 0),
        sigmaX=sigma,
        sigmaY=sigma
    )

    heatmap /= heatmap.max() + 1e-6
    return heatmap


def save_heatmap_overlay(img, heatmap, out_path):
    heatmap_color = cv2.applyColorMap(
        np.uint8(255 * heatmap),
        cv2.COLORMAP_JET
    )

    overlay = cv2.addWeighted(
        img, 0.6,
        heatmap_color, 0.4,
        0
    )

    cv2.imwrite(str(out_path), overlay)


def draw_keypoints(img, kps, radius=2, color=(0, 255, 0)):
    vis = img.copy()
    for x, y in kps:
        cv2.circle(
            vis,
            (int(x), int(y)),
            radius,
            color,
            thickness=-1,
            lineType=cv2.LINE_AA
        )
    return vis


def main():
    parser = ArgumentParser()
    parser.add_argument('image')
    parser.add_argument('--nfeatures', type=int, default=2000)
    parser.add_argument('--sigma', type=float, default=15.0)
    args = parser.parse_args()

    img = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"Cannot read {args.image}")

    # output directory
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(f"heatmaps_{timestamp}")
    out_dir.mkdir(parents=True, exist_ok=True)

    detector_names = ['ORB', 'SIFT', 'Superpoint', 'SiLK', 'R2D2']

    for det_name in detector_names:
        if det_name in ('ORB', 'SIFT'):
            detector = partial(cv_det, name=det_name, nfeatures=args.nfeatures)
            kps, _, _ = detector(img)
            kps = kps[:args.nfeatures]
        else:
            detector = get_detector(det_name)
            kps, score, _ = detector(img)
            indices = np.argsort(-score)[:args.nfeatures]
            kps = kps[indices]

        # --- heatmap ---
        heatmap = build_heatmap(img.shape, kps, sigma=args.sigma)
        heatmap_file = out_dir / f"{det_name}_heatmap.png"
        save_heatmap_overlay(img, heatmap, heatmap_file)

        # --- keypoints ---
        kp_vis = draw_keypoints(img, kps)
        kp_file = out_dir / f"{det_name}_kp.png"
        cv2.imwrite(str(kp_file), kp_vis)

        print(f"[✓] saved {heatmap_file}")
        print(f"[✓] saved {kp_file}")


if __name__ == '__main__':
    main()

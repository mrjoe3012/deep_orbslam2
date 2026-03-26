from argparse import ArgumentParser
from datetime import datetime
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np

from detector_factory import get_detector


DETECTORS = ["ORB", "SIFT", "Superpoint", "SiLK", "R2D2"]


def parse_args():
    parser = ArgumentParser()
    parser.add_argument(
        "images",
        nargs="+",
        help="List of input images"
    )
    parser.add_argument(
        "--output-root",
        default=".",
        help="Root directory for output"
    )
    return parser.parse_args()


def load_image(path: str) -> np.ndarray:
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"Unable to read {path}")
    return img


def orb_detector(img):
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB.create()
    kp, desc = orb.detectAndCompute(img, cv2.Mat(np.array([])))
    responses = np.array([k.response for k in kp]) if kp else np.array([])
    return kp, responses, desc


def sift_detector(img):
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sift = cv2.SIFT.create()
    kp, desc = sift.detectAndCompute(img, cv2.Mat(np.array([])))
    responses = np.array([k.response for k in kp]) if kp else np.array([])
    return kp, responses, desc


def get_detector_fn(name: str):
    if name == "ORB":
        return orb_detector
    if name == "SIFT":
        return sift_detector
    return get_detector(name)


def compute_responses(detector_fn, images):
    all_responses = []

    for img in images:
        _, score, _ = detector_fn(img)
        if score is None:
            continue
        score = np.asarray(score).ravel()
        if score.size > 0:
            all_responses.append(score)

    if not all_responses:
        return np.array([])

    return np.concatenate(all_responses)


def save_histogram(values: np.ndarray, title: str, out_path: Path):
    if values.size == 0:
        print(f"[WARN] No data for {title}, skipping")
        return

    plt.figure()
    plt.hist(values, bins=100, density=True, histtype="step")
    plt.title(title)
    plt.xlabel("Response / Score")
    plt.ylabel("Density")
    plt.tight_layout()
    plt.savefig(out_path)
    plt.close()


def main():
    args = parse_args()

    images = [load_image(p) for p in args.images]

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.output_root) / f"{timestamp}_response_hist"
    out_dir.mkdir(parents=True, exist_ok=True)

    for name in DETECTORS:
        print(f"[INFO] Processing {name}")
        detector_fn = get_detector_fn(name)

        responses = compute_responses(detector_fn, images)

        out_file = out_dir / f"{name.lower()}_response_hist.png"
        save_histogram(
            responses,
            title=f"{name} response distribution",
            out_path=out_file,
        )

        print(f"[INFO] Saved {out_file}")


if __name__ == "__main__":
    main()

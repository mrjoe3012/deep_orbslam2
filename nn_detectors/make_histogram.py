from argparse import ArgumentParser
from detector_factory import get_detector
import cv2
import matplotlib.pyplot as plt
import numpy as np


def parse_args():
    parser = ArgumentParser()
    parser.add_argument("image_1")
    parser.add_argument("image_2")
    parser.add_argument("algorithm")
    parser.add_argument("--output-directory", default=".")
    parser.add_argument("--nfeatures", default=2000, type=int)
    args = parser.parse_args()
    return args


def load_imgs(args):
    img1 = cv2.imread(args.image_1, cv2.IMREAD_COLOR)
    if img1 is None:
        raise RuntimeError(f"Unable to read {args.image_1}")
    img2 = cv2.imread(args.image_2, cv2.IMREAD_COLOR)
    if img2 is None:
        raise RuntimeError(f"Unable to read {args.image_2}")
    return img1, img2


def compute_matches(img1, img2, detector, nfeatures):
    kp1, score1, des1 = detector(img1)
    kp2, score2, des2 = detector(img2)
    des1 = des1[np.argsort(-score1)][:nfeatures]
    des2 = des2[np.argsort(-score2)][:nfeatures]
    print(f'{des1.shape=}')
    norm = cv2.NORM_L2 if detector != orb_detector else cv2.NORM_HAMMING
    bf = cv2.BFMatcher.create(norm)
    matches = bf.match(des1, des2)
    all_distances = []
    for i in range(len(des1)):
        for j in range(i + 1, len(des2)):
            all_distances.append(cv2.norm(des1[i], des2[j], norm))
    return matches, np.array(all_distances)


def orb_detector(img):
    if len(img.shape) == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB.create()
    kp, desc = orb.detectAndCompute(img, cv2.Mat(np.array([])))
    return None, np.array([x.response for x in kp]), desc


def sift_detector(img):
    if len(img.shape) == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sift = cv2.SIFT.create()
    kp, desc = sift.detectAndCompute(img, cv2.Mat(np.array([])))
    return None, np.array([x.response for x in kp]), desc


def print_stats(name: str, arr: np.ndarray):
    arr = np.asarray(arr)

    if arr.size == 0:
        print(f"Stats for {name}: empty array")
        return

    print(f"Stats for {name}")
    print(f"\tcount: {arr.size}")
    print(f"\tmean: {np.mean(arr)}")
    print(f"\tstd:  {np.std(arr)}")
    print(f"\tmin:  {np.min(arr)}")
    print(f"\tmax:  {np.max(arr)}")

    percentiles = [1, 5, 10, 25, 50, 75, 90, 95, 99]
    p = np.percentile(arr, percentiles)

    print("\tpercentiles:")
    for perc, val in zip(percentiles, p):
        print(f"\t  p{perc:>2}: {val}")


def main():
    args = parse_args()
    img1, img2 = load_imgs(args)
    if args.algorithm == "ORB":
        detector = orb_detector
    elif args.algorithm == "SIFT":
        detector = sift_detector
    else:
        detector = get_detector(args.algorithm)
    matches, all_distances = compute_matches(img1, img2, detector, args.nfeatures)
    match_distances = np.array([x.distance for x in matches])
    print_stats("Match Distances", match_distances)
    print_stats("All Distances", all_distances)
    _, bins, _ = plt.hist(
        all_distances, label="All Distances", density=True, histtype="step"
    )
    plt.hist(
        match_distances,
        bins=bins,
        label="Matched Distances",
        density=True,
        histtype="step",
    )
    plt.legend()
    plt.title(f"{args.algorithm} Descriptor Distances")
    plt.savefig(f"{args.algorithm.lower()}_descriptor_distances.png")
    plt.show()


if __name__ == "__main__":
    main()

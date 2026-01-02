import numpy as np
from argparse import ArgumentParser

def read_trajectory(path):
    with open(path, 'r') as f:
        lines = f.readlines()
    lines = [x.strip() for x in lines]
    lines = [x for x in lines if len(x)]
    numbers = [x.split(' ') for x in lines]
    numbers = [[float(x) for x in row] for row in numbers]
    return np.array(numbers)

def main():
    parser = ArgumentParser()
    parser.add_argument('gt', type=str)
    parser.add_argument('traj', type=str)
    args = parser.parse_args()
    gt_path = args.gt
    traj_path = args.traj
    gt = read_trajectory(gt_path)
    gt = gt.reshape(-1, 3, 4)
    traj = read_trajectory(traj_path)
    dist = np.cumsum(np.linalg.norm(np.diff(gt[..., -1], axis=0), axis=-1))
    errs = np.linalg.norm((gt[..., -1] - traj[:, 1:4]), axis=-1)[1:]
    print(f"Error: {np.mean(((100*errs)/dist)):.2f}%")

if __name__ == '__main__':
    main()

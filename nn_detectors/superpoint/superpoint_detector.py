from importlib import resources
from .superpoint import SuperPoint
import numpy as np
import cv2
import torch
import os.path as path

__all__ = ['SuperpointDetector']

class SuperpointDetector:
    def __init__(self):
        self._model = SuperPoint()
        with open(path.join(path.dirname(__file__), "superpoint_v6_from_tf.pth"), 'rb') as f:
            self._model.load_state_dict(torch.load(f))
            self._model.eval()
            if torch.cuda.is_available():
                self._model = self._model.to('cuda')
    def __call__(self, img: np.ndarray, batch: bool = False):
        if not batch:
            if len(img.shape) == 3:
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            else:
                img = img[..., None]
            img = np.expand_dims(np.transpose(img, (2, 0, 1)), 0)
            img_tensor = torch.from_numpy(img.astype(np.float32) / 255.0)
            if torch.cuda.is_available():
                img_tensor = img_tensor.cuda()
            img = img_tensor
        else:
            all_kp = []
            all_scores = []
            all_des = []
            for im in img:
                kp, score, des = self(im, batch=False)
                all_kp.append(kp)
                all_scores.append(score)
                all_des.append(des)
            return all_kp, all_scores, all_des
        with torch.no_grad():
            kp, des, scores = self._model(img)
            if not batch:
                kp_np = kp[0].cpu().detach().numpy()
                des_np = des[0].cpu().detach().numpy()
                scores_np = scores[0].cpu().detach().numpy()
            else:
                kp_np = kp.cpu().detach().numpy()
                des_np = des.cpu().detach().numpy()
                scores_np = scores.cpu().detach().numpy()
        return kp_np, scores_np, des_np
    
    @property
    def descriptor_length(self):
        return 256

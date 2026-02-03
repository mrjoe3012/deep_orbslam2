import torch
import numpy as np
import cv2
from silk import load_model
from silk.backbones.silk.silk import from_feature_coords_to_image_coords


class SiLKDetector:
    def __init__(self):
        self._model = load_model(nms=0.0)
        self._model = self._model.eval()
        if torch.cuda.is_available():
            self._model = self._model.cuda()

    def __call__(self, img: np.ndarray, batch: bool = False):
        if not batch:
            if len(img.shape) == 3:
                img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        else:
            new_img = []
            for i in range(len(img)):
                if len(img[i].shape) == 3:
                    new_img.append(cv2.cvtColor(img[i], cv2.COLOR_BGR2GRAY))
                else:
                    new_img.append(img[i])
            img = new_img
            img = np.array(img)
        if img.dtype == np.uint8:
            img = img / 255.0
        if not batch:
            img_tensor = torch.tensor(img, dtype=torch.float32)[None, None]
        else:
            img_tensor = torch.tensor(img, dtype=torch.float32)[:, None]
        if torch.cuda.is_available():
            img_tensor = img_tensor.cuda()
        with torch.no_grad():
            kps, des = self._model(img_tensor)
            kps = from_feature_coords_to_image_coords(self._model, kps)
            if not batch:
                kps = kps[0].detach().cpu().numpy()
                des = des[0].detach().cpu().numpy()
            else:
                kps = [x.detach().cpu().numpy() for x in kps]
                des = [x.detach().cpu().numpy() for x in des]
        if not batch:
            kp = kps[..., [1, 0]]
            scores = kps[..., -1]
        else:
            kp = [x[..., [1, 0]] for x in kps]
            scores = [x[..., -1] for x in kps]
        return kp, scores, des

    @property
    def descriptor_length(self) -> int:
        return 128

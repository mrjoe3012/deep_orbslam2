from r2d2.extract import load_model, get_checkpoint_path, process_img
import torch
import numpy as np

__all__ = ["R2D2Detector"]


class R2D2Detector:
    def __init__(self) -> None:
        self._checkpoint_path = get_checkpoint_path("r2d2_WASF_N16")
        self._checkpoint = torch.load(self._checkpoint_path)
        self._model = load_model(self._checkpoint, verbose=False)
        if torch.cuda.is_available():
            self._model = self._model.cuda()

    def __call__(self, img: np.ndarray, batch: bool = False):
        if batch is True:
            all_kp = []
            all_score = []
            all_des = []
            for im in img:
                kp, s, des = self(im, False)
                all_kp.append(kp)
                all_score.append(s)
                all_des.append(des)
            return all_kp, all_score, all_des
        else:
            assert len(img.shape) == 3, "Non BGR image detected"
            xys, desc = process_img(img, self._model, is_bgr=True)
            return xys[:, :2], xys[:, -1], desc

    @property
    def descriptor_length(self) -> int:
        return 128

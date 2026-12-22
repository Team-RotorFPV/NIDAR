import numpy as np
import pytest

from drone import vision


@pytest.mark.parametrize("height", [3.5, 10])
def test_centre_remaps_pixels_and_excludes_padding(monkeypatch, height):
    frame = np.zeros((720, 1280, 3), np.uint8)

    def detect(image, *args, **kwargs):
        assert image.shape == (160, 256, 3) and kwargs["imgsz"] == (160, 256)  # the size of the ncnn model
        rows, cols = np.where(image[:, :, 0] == 0)
        x = cols.min() + (cols.max() - cols.min() + 1) * 0.75
        y = rows.min() + (rows.max() - rows.min() + 1) * 0.25
        return [{"px": x, "py": y, "box": [x-5, y-5, x+5, y+5]}, {"px": 1, "py": 1}]

    monkeypatch.setattr(vision, "find_people", detect)
    person, = vision._centre_people(frame, None, 0.25, 256, height)
    assert (person["px"], person["py"]) == pytest.approx((960, 180))
    x1, y1, x2, y2 = person["box"]
    assert 0 <= x1 < 960 < x2 <= 1280 and 0 <= y1 < 180 < y2 <= 720

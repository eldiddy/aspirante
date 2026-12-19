import os
import sys

import numpy as np
import pytest
import yaml
from PIL import Image

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src"))


class MapInfo(object):
    """The parts of nav_msgs/OccupancyGrid that the planner reads."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.data = data
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y


def load_map(yaml_path):
    """Load a map_server map as an OccupancyGrid would carry it.

    Applies map_server's trinary rule: p = (255 - v) / 255 (or v / 255 when
    negate is set); p > occupied_thresh -> 100, p < free_thresh -> 0,
    otherwise -1. The image is flipped so that row 0 is at the map origin.
    """
    with open(yaml_path) as fh:
        meta = yaml.safe_load(fh)
    image_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    pixels = np.asarray(Image.open(image_path).convert("L"), dtype=np.float64)
    p = pixels / 255.0 if meta.get("negate", 0) else (255.0 - pixels) / 255.0
    occ = np.full(pixels.shape, -1, dtype=np.int8)
    occ[p > meta["occupied_thresh"]] = 100
    occ[p < meta["free_thresh"]] = 0
    occ = np.flipud(occ)
    height, width = occ.shape
    return MapInfo(occ.ravel().tolist(), width, height, float(meta["resolution"]),
                   float(meta["origin"][0]), float(meta["origin"][1]))


@pytest.fixture(params=["aspirante_test1", "aspirante_test2"])
def test_map(request):
    return load_map(os.path.join(REPO, "map", request.param + ".yaml"))

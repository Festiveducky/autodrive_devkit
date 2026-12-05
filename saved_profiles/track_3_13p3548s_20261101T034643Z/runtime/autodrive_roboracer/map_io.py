"""Save a received occupancy grid as Nav2-compatible trinary PGM/YAML."""

import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


def save_occupancy(prefix, data, resolution, origin):
    values = np.asarray(data)
    if (values.ndim != 2 or min(values.shape) < 1 or not np.isfinite(values).all()
            or not np.isin(values, np.arange(-1, 101)).all()
            or not math.isfinite(resolution) or resolution <= 0
            or len(origin) != 3 or not all(math.isfinite(v) for v in origin)):
        raise ValueError('invalid occupancy grid or origin')
    prefix = Path(prefix)
    image, metadata = Path(str(prefix)+'.pgm'), Path(str(prefix)+'.yaml')
    if image.exists() or metadata.exists():
        raise ValueError('refusing to overwrite a saved map')
    pixels = np.full(values.shape, 205, dtype=np.uint8)
    pixels[(values >= 0) & (values < 25)] = 254
    pixels[values > 65] = 0
    temporary = Path(str(image)+'.tmp')
    Image.fromarray(np.flipud(pixels)).save(temporary, format='PPM')
    temporary.replace(image)
    payload = dict(image=image.name, mode='trinary', resolution=float(resolution),
                   origin=[float(x) for x in origin], negate=0,
                   occupied_thresh=.65, free_thresh=.25)
    temporary = Path(str(metadata)+'.tmp')
    temporary.write_text(yaml.safe_dump(payload))
    temporary.replace(metadata)

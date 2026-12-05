"""Read the flat Nav2 map metadata on the host without a YAML dependency."""
import json
import math
from pathlib import Path
import re


def read_preview_metadata(filename):
    filename = Path(filename)
    values = {}
    origin = []
    reading_origin = False
    for raw in filename.read_text(encoding='utf-8').splitlines():
        line = re.split(r'\s+#', raw, maxsplit=1)[0].strip()
        if not line or line.startswith('#'):
            continue
        if reading_origin and line.startswith('- '):
            origin.append(float(line[2:]))
            continue
        reading_origin = False
        key, separator, value = line.partition(':')
        if not separator:
            continue
        value = value.strip()
        if key == 'origin':
            if value:
                origin = json.loads(value)
            else:
                reading_origin = True
        elif key == 'resolution':
            values[key] = float(value)
        elif key == 'image':
            if value.startswith('"'):
                value = json.loads(value)
            elif value.startswith("'") and value.endswith("'"):
                value = value[1:-1].replace("''", "'")
            values[key] = value
    if (not values.get('image') or not math.isfinite(values.get('resolution', 0.))
            or values.get('resolution', 0.) <= 0 or len(origin) != 3
            or not all(math.isfinite(float(value)) for value in origin)):
        raise ValueError('Map preview needs an image, positive resolution and a three-value origin.')
    return dict(image=(filename.parent/values['image']).resolve(),
                resolution=values['resolution'], origin=tuple(float(value) for value in origin))


def world_to_image(point, metadata, height):
    """Nav2 origin is the bottom-left image corner, with its own yaw."""
    ox, oy, yaw = metadata['origin']
    dx, dy = point[0]-ox, point[1]-oy
    c, s = math.cos(yaw), math.sin(yaw)
    return ((c*dx+s*dy)/metadata['resolution'],
            height-(-s*dx+c*dy)/metadata['resolution'])

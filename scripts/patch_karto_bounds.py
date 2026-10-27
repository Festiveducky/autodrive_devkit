"""Patch the confirmed maximum-edge raster bug in SLAM Toolbox 2.6.10 source.

Pass the extracted source root. This changes a separate source workspace, never the
system installation. Refuses unexpected source rather than applying a fuzzy patch.
"""

import argparse
import hashlib
from pathlib import Path


def patch(root):
    header = Path(root)/'lib/karto_sdk/include/karto_sdk/Karto.h'
    text = header.read_text()
    before = hashlib.sha256(header.read_bytes()).hexdigest()
    for dimension in ('Width', 'Height'):
        old = (f'r{dimension} = static_cast<kt_int32s>('
               f'math::Round(size.Get{dimension}() * scale));')
        new = old[:-1]+' + 1;'
        if new in text:
            continue
        if text.count(old) != 1:
            raise ValueError('unexpected Karto ComputeDimensions source; patch not applied')
        text = text.replace(old, new)
    header.write_text(text)
    return dict(header=str(header), before_sha256=before,
                after_sha256=hashlib.sha256(header.read_bytes()).hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source_root')
    print(patch(parser.parse_args().source_root))

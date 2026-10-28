"""Saved map catalog; source diagnostics and measured lap archives remain immutable."""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import uuid


def _events(root):
    result = []
    file = root/'session.jsonl'
    if file.exists():
        for line in file.read_text(encoding='utf-8', errors='replace').splitlines():
            try:
                result.append(json.loads(line))
            except ValueError:
                pass
    return result


def describe_source(base, source):
    base = Path(base).resolve()
    root = (base/source).resolve()
    if base not in root.parents:
        raise ValueError('Map source must be inside the workspace.')
    if (root/'map.json').exists():
        result = json.loads((root/'map.json').read_text(encoding='utf-8'))
        result['origin_source'] = result['source']
        result.update(source=root.relative_to(base).as_posix(), map_file=str(root/result['map_file']))
        return result
    events = _events(root)
    plans = [e for e in events if e.get('phase') == 'planning']
    if plans:
        event = plans[-1]
        options = next((e.get('options', {}) for e in events if e.get('phase') == 'starting'), {})
        map_file = root/'mapping'/(event['map_prefix'].rsplit('/', 1)[-1]+'.yaml')
        initial = next((e['initial_pose'] for e in events if e.get('phase') == 'mapping'), [0., 0., 0.])
        result = dict(track_id=options.get('track_id', 'unknown'), clockwise=event['clockwise'],
                      planning_start=event['initial_pose'], initial_pose=initial,
                      meters_per_encoder_unit=options.get('meters_per_encoder_unit', 0.))
    elif (root/'manifest.json').exists():
        manifest = json.loads((root/'manifest.json').read_text(encoding='utf-8'))
        map_file = root/manifest['map_file']
        with (root/'route/path.csv').open(encoding='utf-8') as stream:
            points = [(float(row['x_m']), float(row['y_m'])) for row in csv.DictReader(stream)]
        area = sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(points, points[1:]+points[:1]))
        result = dict(track_id=manifest['track_id'], clockwise=area < 0,
                      planning_start=manifest['initial_pose'], initial_pose=manifest['initial_pose'],
                      meters_per_encoder_unit=manifest.get('meters_per_encoder_unit', 0.))
    else:
        raise ValueError('No saved mapping metadata in '+str(source))
    if not map_file.is_file():
        raise ValueError('Map file is missing: '+str(map_file))
    result.update(source=root.relative_to(base).as_posix(), map_file=str(map_file), name=root.name)
    return result


def list_maps(base, track=None):
    base = Path(base)
    roots = [*sorted((base/'saved_maps').glob('*/map.json')),
             *sorted((base/'diagnostics').glob('launcher_map_*/session.jsonl')),
             *sorted((base/'saved_profiles').glob('*/manifest.json'))]
    result = []
    for file in roots:
        try:
            item = describe_source(base, file.parent.relative_to(base).as_posix())
            if track is None or item['track_id'] == track:
                result.append(item)
        except (OSError, ValueError, KeyError):
            continue
    return result


def save_map(base, source):
    import yaml
    base = Path(base).resolve()
    item = describe_source(base, source)
    if 'map_id' in item:
        return item
    map_file = Path(item['map_file'])
    metadata = yaml.safe_load(map_file.read_text())
    image = (map_file.parent/metadata['image']).resolve()
    identity = hashlib.sha256(map_file.read_bytes()+image.read_bytes()).hexdigest()[:16]
    map_id = item['name']+'_'+identity
    root = base/'saved_maps'/map_id
    if root.exists():
        return describe_source(base, root.relative_to(base).as_posix())
    root.parent.mkdir(parents=True, exist_ok=True)
    staging = root.parent/('.'+uuid.uuid4().hex)
    staging.mkdir()
    try:
        shutil.copy2(image, staging/image.name)
        metadata['image'] = image.name
        (staging/'map.yaml').write_text(yaml.safe_dump(metadata))
        record = dict(item, map_id=map_id, map_file='map.yaml')
        calibration = base/'config/encoder_calibration.json'
        if not record.get('meters_per_encoder_unit') and calibration.exists():
            record['meters_per_encoder_unit'] = json.loads(calibration.read_text())['meters_per_encoder_unit']
        (staging/'map.json').write_text(json.dumps(record, indent=2)+'\n')
        staging.rename(root)
    except BaseException:
        shutil.rmtree(staging)
        raise
    return describe_source(base, root.relative_to(base).as_posix())


def saved_map_copy(base, source):
    item = describe_source(base, source)
    if item.get('map_id'):
        return item
    for file in (Path(base)/'saved_maps').glob('*/map.json'):
        try:
            saved = json.loads(file.read_text(encoding='utf-8'))
            if saved['source'] == item['source']:
                return describe_source(base, file.parent.relative_to(Path(base)).as_posix())
        except (OSError, ValueError, KeyError):
            continue
    return None


def list_generated(base, source):
    saved = saved_map_copy(base, source)
    map_id = saved['map_id'] if saved else None
    result = []
    for file in sorted((Path(base)/'generated_paths').glob('*/*/generation.json')):
        try:
            row = json.loads(file.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            continue
        if row['map_id'] == map_id:
            row['directory'] = str(file.parent)
            result.append(row)
    return result

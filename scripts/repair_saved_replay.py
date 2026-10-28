"""Repair only known replay-startup regressions in verified frozen archives.

Save every original edited file and checksum in an external ZIP before writing.
Maps, paths, controller settings, profiles and manifests are never edited.
"""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import zipfile

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
from autodrive_roboracer.race_presets import seal, verify

OLD = """        racing['nmpc_tracker']['ros__parameters']['speed_profile_strategy'] = self.options[
            'path_generator']
"""
NEW = """        # Mapping selects a new strategy. Saved replay configs are keyed by
        # the launched node name and must retain their archived strategy.
        if 'nmpc_tracker' in racing:
            racing['nmpc_tracker']['ros__parameters']['speed_profile_strategy'] = self.options[
                'path_generator']
        elif 'race_driver' not in racing or 'ros__parameters' not in racing['race_driver']:
            raise ValueError('controller config must contain nmpc_tracker or race_driver parameters')
"""
RATE_OLD = "        steering_rate=values['steering_rate'], wheelbase=values['lf']+values['lr']))"
RATE_NEW = """        steering_rate=values['steering_rate'], wheelbase=values['lf']+values['lr'],
        strategy=values.get('speed_profile_strategy', 'original')))"""


def main():
    lock = BASE/'diagnostics/launcher_state.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    lock.mkdir()  # An active launcher or library edit blocks all repair writes.
    originals, changes = {}, {}
    try:
        (lock/'archive_repair').write_text('Replay startup repair')
        for manifest in sorted((BASE/'saved_profiles').glob('*/manifest.json')):
            root = manifest.parent
            if root.name.startswith('.'):
                continue
            verify(root)
            runtime = root/'runtime/autodrive_roboracer'
            session = runtime/'race_session_node.py'
            content = session.read_text(encoding='utf-8')
            if OLD in content:
                changes[session] = content.replace(OLD, NEW, 1).encode('utf-8')
            replay = runtime/'preset_replay.py'
            if replay.exists():
                content = replay.read_text(encoding='utf-8')
                reference = (runtime/'racing_reference.py').read_text(encoding='utf-8')
                if RATE_OLD in content and 'strategy: str' in reference:
                    changes[replay] = content.replace(RATE_OLD, RATE_NEW, 1).encode('utf-8')
        if not changes:
            print('All saved replay runtimes already contain the compatibility fixes.')
            return
        roots = sorted(set(path.parents[2] for path in changes))
        for path in [*changes, *(root/'SHA256SUMS' for root in roots)]:
            originals[path] = path.read_bytes()
        output = BASE/'diagnostics'/('saved_replay_repair_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
        output.mkdir()
        with zipfile.ZipFile(output/'originals.zip', 'x', zipfile.ZIP_DEFLATED) as archive:
            for path, data in originals.items():
                archive.writestr(path.relative_to(BASE).as_posix(), data)
        try:
            for path, data in changes.items():
                path.write_bytes(data)
            for root in roots:
                seal(root)
                verify(root)
                before = dict(line.split('  ', 1)[::-1] for line in
                              originals[root/'SHA256SUMS'].decode().splitlines())
                after = dict(line.split('  ', 1)[::-1] for line in
                             (root/'SHA256SUMS').read_text().splitlines())
                allowed = {path.relative_to(root).as_posix() for path in changes if root in path.parents}
                assert before.keys() == after.keys()
                assert all(before[name] == after[name] for name in before if name not in allowed)
        except Exception:
            for path, data in originals.items():
                path.write_bytes(data)
            raise
        audit = dict(backup=str(output/'originals.zip'), repaired_presets=[root.name for root in roots],
                     changed_files={path.relative_to(BASE).as_posix(): hashlib.sha256(data).hexdigest()
                                    for path, data in changes.items()},
                     unchanged='All map/path/profile/controller/manifest and other archive hashes')
        (output/'report.json').write_text(json.dumps(audit, indent=2)+'\n')
        print(json.dumps(audit, indent=2))
    finally:
        (lock/'archive_repair').unlink(missing_ok=True)
        lock.rmdir()


if __name__ == '__main__':
    main()

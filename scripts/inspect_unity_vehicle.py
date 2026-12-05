"""Read serialized WheelCollider settings from a Unity build, without modifying it.

Requires optional UnityPy tooling, outside the ROS runtime. Serialized settings do
not establish whether scripts override them at runtime or expose per-wheel slip.
"""

import argparse
import hashlib
import json
from pathlib import Path


def main():
    import UnityPy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('simulator_directory')
    parser.add_argument('output')
    args = parser.parse_args()
    asset = Path(args.simulator_directory)/'Data'/'level0'
    env = UnityPy.load(str(asset))
    objects = {o.path_id: o for o in env.objects}
    wheels = []
    for o in env.objects:
        if o.type.name != 'WheelCollider':
            continue
        d = o.read_typetree()
        game = objects[d['m_GameObject']['m_PathID']].read_typetree()
        wheels.append(dict(name=game['m_Name'], path_id=o.path_id,
                           radius_m=d['m_Radius'], enabled=d['m_Enabled'],
                           sideways_friction=d['m_SidewaysFriction'],
                           forward_friction=d['m_ForwardFriction']))
    report = dict(source_asset=str(asset.resolve()),
                  source_sha256=hashlib.sha256(asset.read_bytes()).hexdigest(),
                  read_only=True, wheels=wheels,
                  caveat='serialized configuration; runtime overrides and live slip not observed')
    report['rigidbodies'] = [o.read_typetree() for o in env.objects
                            if o.type.name == 'Rigidbody']
    report['wheel_components'] = [o.read_typetree() for o in env.objects
                                 if o.type.name == 'WheelCollider']
    settings = asset.parent/'globalgamemanagers'
    if settings.is_file():
        settings_env = UnityPy.load(str(settings))
        report['settings_sha256'] = hashlib.sha256(settings.read_bytes()).hexdigest()
        report['physics_and_time'] = {o.type.name: o.read_typetree()
            for o in settings_env.objects if o.type.name in ('PhysicsManager', 'TimeManager')}
    Path(args.output).write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()

"""Generated candidate deletion preserves maps, verified archives and active runs."""
import json

import pytest

from autodrive_roboracer.map_library import delete_generated, list_generated


def library(base):
    saved = base/'saved_maps/example'
    saved.mkdir(parents=True)
    (saved/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', clockwise=False,
        initial_pose=[0, 0, 0], planning_start=[1, 0, 0])))
    (saved/'map.yaml').write_bytes(b'original map')
    verified = base/'saved_profiles/measured'
    verified.mkdir(parents=True)
    (verified/'path.npz').write_bytes(b'independent verified path')
    for name in ('candidate', 'other'):
        root = base/'generated_paths/example'/name
        root.mkdir(parents=True)
        (root/'generation.json').write_text(json.dumps(dict(map_id='example', track_id='track_2',
            generator='original', estimated_lap_s=12.)))
        (root/'path.npz').write_bytes(name.encode())
    return saved, verified


def test_delete_removes_only_selected_candidate_and_keeps_recoverable_bytes(tmp_path):
    from pathlib import Path
    saved, verified = library(tmp_path)
    root = tmp_path/'generated_paths/example/candidate'
    before = {file.name: file.read_bytes() for file in root.iterdir()}
    result = delete_generated(tmp_path, 'generated_paths/example/candidate', 'track_2')
    assert not root.exists()
    trash = Path(result['trash'])
    assert trash.parent == root.parent/'.deleted'
    assert {file.name: file.read_bytes() for file in trash.iterdir()} == before
    assert (saved/'map.yaml').read_bytes() == b'original map'
    assert (verified/'path.npz').read_bytes() == b'independent verified path'
    assert [Path(row['directory']).name for row in list_generated(tmp_path, 'saved_maps/example')] == ['other']
    assert not (tmp_path/'diagnostics/launcher_state.lock').exists()


def test_active_launcher_lock_prevents_deletion_without_modifying_the_lock(tmp_path):
    library(tmp_path)
    lock = tmp_path/'diagnostics/launcher_state.lock'
    lock.mkdir(parents=True)
    marker = lock/'owner'
    marker.write_text('active run')
    with pytest.raises(RuntimeError, match='Stop the active run'):
        delete_generated(tmp_path, 'generated_paths/example/candidate', 'track_2')
    assert marker.read_text() == 'active run'
    assert (tmp_path/'generated_paths/example/candidate/path.npz').exists()


@pytest.mark.parametrize('directory', ['saved_profiles/measured', 'generated_paths',
                                      'generated_paths/example', '../outside',
                                      'generated_paths/example/../example/candidate'])
def test_invalid_directory_cannot_target_maps_or_verified_archives(tmp_path, directory):
    saved, verified = library(tmp_path)
    with pytest.raises(ValueError):
        delete_generated(tmp_path, directory, 'track_2')
    assert (saved/'map.yaml').exists() and (verified/'path.npz').exists()


def test_stale_track_selection_is_rejected_and_edit_lock_released(tmp_path):
    library(tmp_path)
    with pytest.raises(ValueError, match='map or track changed'):
        delete_generated(tmp_path, 'generated_paths/example/candidate', 'wrong_track')
    assert (tmp_path/'generated_paths/example/candidate/path.npz').exists()
    assert not (tmp_path/'diagnostics/launcher_state.lock').exists()

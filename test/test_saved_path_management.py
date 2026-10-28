"""Track reassignment, recoverable deletion, archive integrity and shared locks."""

import json
from pathlib import Path

import pytest

from autodrive_roboracer.race_presets import (
    best_for_track, list_presets, manage_saved_path, seal, verify,
)


def library(tmp_path):
    root = tmp_path/'saved_profiles'
    folder = root/'track_2_accidental'
    folder.mkdir(parents=True)
    (folder/'manifest.json').write_text(json.dumps(dict(
        preset=folder.name, track_id='track_2', best_unity_lap_s=7.3, frozen=True)))
    (folder/'path.npz').write_bytes(b'original path bytes')
    (folder/'controller.yaml').write_bytes(b'original controller bytes')
    seal(folder)
    return root, folder


def test_move_reassigns_track_and_preserves_assets_identity_and_checksums(tmp_path):
    root, folder = library(tmp_path)
    files = {p.name: p.read_bytes() for p in folder.iterdir()}
    result = manage_saved_path(root, folder.name, track='track_1')
    assert result['previous_track'] == 'track_2'
    assert best_for_track(root, 'track_2') is None
    assert best_for_track(root, 'track_1')['preset'] == folder.name
    assert verify(folder) == 3
    for name in ('path.npz', 'controller.yaml'):
        assert (folder/name).read_bytes() == files[name]
    moved = (folder/'manifest.json').read_bytes()
    assert manage_saved_path(root, folder.name, track='track_1')['action'] == 'unchanged'
    assert (folder/'manifest.json').read_bytes() == moved


def test_delete_removes_listing_and_best_but_keeps_exact_recoverable_archive(tmp_path):
    root, folder = library(tmp_path)
    before = {p.name: p.read_bytes() for p in folder.iterdir()}
    result = manage_saved_path(root, folder.name, delete=True)
    assert not folder.exists()
    assert list_presets(root) == []
    assert best_for_track(root, 'track_2') is None
    trash = Path(result['trash'])
    assert trash.parent == root/'.deleted'
    assert verify(trash) == 3
    assert {p.name: p.read_bytes() for p in trash.iterdir()} == before


def test_shared_launcher_lock_blocks_edit_without_changing_archive(tmp_path):
    root, folder = library(tmp_path)
    lock = tmp_path/'diagnostics/launcher_state.lock'
    lock.mkdir(parents=True)
    with pytest.raises(RuntimeError, match='Stop the active run'):
        manage_saved_path(root, folder.name, track='track_1')
    assert lock.exists()
    assert best_for_track(root, 'track_2')
    assert verify(folder) == 3


@pytest.mark.parametrize('preset,track', [('../outside', 'track_1'), ('track_2_accidental', '../bad')])
def test_names_cannot_escape_library(tmp_path, preset, track):
    root, folder = library(tmp_path)
    with pytest.raises(ValueError):
        manage_saved_path(root, preset, track=track)
    assert verify(folder) == 3


def test_corrupt_archive_cannot_be_resealed_by_track_edit(tmp_path):
    root, folder = library(tmp_path)
    (folder/'path.npz').write_bytes(b'corrupt')
    original = (folder/'manifest.json').read_bytes()
    with pytest.raises(ValueError, match='checksum mismatch'):
        manage_saved_path(root, folder.name, track='track_1')
    assert (folder/'manifest.json').read_bytes() == original
    assert not (tmp_path/'diagnostics/launcher_state.lock').exists()


def test_checksum_write_failure_rolls_back_manifest_and_releases_lock(tmp_path, monkeypatch):
    root, folder = library(tmp_path)
    before = {p.name: p.read_bytes() for p in folder.iterdir()}
    replace = Path.replace
    failed = False

    def fail_once(source, target):
        nonlocal failed
        if Path(target).name == 'SHA256SUMS' and not failed:
            failed = True
            raise OSError('simulated disk error')
        return replace(source, target)

    monkeypatch.setattr(Path, 'replace', fail_once)
    with pytest.raises(OSError, match='simulated disk error'):
        manage_saved_path(root, folder.name, track='track_1')
    assert {p.name: p.read_bytes() for p in folder.iterdir()} == before
    assert verify(folder) == 3
    assert not (tmp_path/'diagnostics/launcher_state.lock').exists()

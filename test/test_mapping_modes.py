"""Mapping selection propagates through the GUI and launcher, without driving."""

import pytest

import racing_gui as gui
from autodrive_roboracer.racing_manager import command


@pytest.mark.parametrize('mode', ['wall_follow', 'follow_gap', 'slam_explorer'])
def test_gui_and_manager_forward_mapping_selection(mode, tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(gui, 'prepare', lambda *args: None)
    monkeypatch.setattr(gui, 'run', lambda args, *rest: calls.append(args))
    gui.execute('map', mapping_mode=mode)
    args = calls[-1]
    assert args[args.index('--mapping-mode')+1] == mode
    args = command('map', 'track_3', 1, '', tmp_path, mapping_mode=mode)
    assert 'mapping_mode:='+mode in args


def test_mapping_selector_does_not_change_saved_replay(monkeypatch):
    calls = []
    monkeypatch.setattr(gui, 'prepare', lambda *args: None)
    monkeypatch.setattr(gui, 'run', lambda args, *rest: calls.append(args))
    gui.execute('run', mapping_mode='follow_gap')
    assert '--mapping-mode' not in calls[-1]


def test_unknown_mapping_selection_rejected_before_startup(tmp_path, monkeypatch):
    monkeypatch.setattr(gui, 'prepare', lambda *args: pytest.fail('unexpected startup'))
    with pytest.raises(ValueError, match='mapping controller'):
        gui.execute('map', mapping_mode='invalid')
    with pytest.raises(ValueError, match='mapping controller'):
        command('map', 'track_3', 1, '', tmp_path, mapping_mode='invalid')

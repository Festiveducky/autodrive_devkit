"""Host Tk lifecycle checks using an isolated library, without launching Docker."""

import importlib.util
from pathlib import Path
import sys

import pytest

from test_saved_path_management import library


pytestmark = pytest.mark.skipif(sys.platform != 'win32', reason='host Windows Tk test')


@pytest.fixture(scope='module')
def tk_root():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    yield root
    root.destroy()


@pytest.fixture
def window(tmp_path, monkeypatch, tk_root):
    base = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(base))
    spec = importlib.util.spec_from_file_location('test_racing_gui_module', base/'racing_gui.py')
    gui = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gui)
    library(tmp_path)
    monkeypatch.setattr(gui, 'ROOT', tmp_path)
    root = tk_root
    view = gui.RacingWindow(root)
    root.update_idletasks()
    yield view, tmp_path
    root.withdraw()
    for identity in root.tk.call('after', 'info'):
        root.after_cancel(identity)
    for child in root.winfo_children():
        child.destroy()


def test_move_switches_track_and_preserves_selected_saved_path(window):
    view, base = window
    preset = view.selected_saved()
    assert not view.move_button.instate(['disabled'])
    view.edit_saved(preset, track='track_1')
    assert view.track.get() == 'track_1'
    assert view.selected_saved() == preset
    assert view.presets['values']
    view.track.set('track_2')
    view.refresh()
    assert not view.records
    assert view.move_button.instate(['disabled'])
    assert view.delete_button.instate(['disabled'])


@pytest.mark.parametrize('speed,button', [(3., 'calibration_button'), (4., 'calibration4_button')])
def test_calibration_button_dispatches_without_saved_route_and_disables_until_done(window, monkeypatch, speed, button):
    import threading
    view, _ = window
    dispatched = []
    class FakeThread:
        def __init__(self, **kwargs):
            dispatched.append(kwargs)
        def start(self):
            pass
    monkeypatch.setattr(threading, 'Thread', FakeThread)
    view.records = {}
    view.preset.set('')
    getattr(view, button).invoke()
    assert dispatched[-1]['args'][0] == 'calibrate'
    assert dispatched[-1]['kwargs']['calibration_speed'] == speed
    assert view.busy and view.calibration_button.instate(['disabled'])
    assert view.calibration4_button.instate(['disabled'])
    view.messages.put(None)
    view.poll()
    assert not view.busy and not view.calibration_button.instate(['disabled'])
    assert not view.calibration4_button.instate(['disabled'])


def test_calibration_execute_builds_and_dispatches_through_owned_launcher(window, monkeypatch):
    import sys
    view, _ = window
    gui = sys.modules.get(type(view).__module__)
    if gui is None:
        # The test fixture loads the module without registering it in sys.modules.
        scope = view.worker.__func__.__globals__
    else:
        scope = vars(gui)
    calls = []
    monkeypatch.setitem(scope, 'prepare', lambda mapping, log: calls.append(('prepare', mapping)))
    monkeypatch.setitem(scope, 'run', lambda args, log: calls.append(('run', args)))
    scope['execute']('calibrate')
    assert calls[0] == ('prepare', False)
    assert calls[1][0] == 'run' and 'calibrate' in calls[1][1]


def test_mapping_mode_selection_persists_after_gui_reload(window):
    import json
    view, base = window
    assert view.mapping_mode.get() == 'Wall follower (right wall)'
    label = 'Follow the gap (no straight preference)'
    view.mapping_modes.set(label)
    view.mapping_modes.event_generate('<<ComboboxSelected>>')
    view.root.update()
    saved = json.loads((base/'diagnostics/gui_settings.json').read_text())
    assert saved['mapping_mode'] == 'follow_gap'
    reloaded = type(view)(view.root)
    assert reloaded.mapping_mode.get() == label


def test_delete_button_confirms_then_removes_and_refreshes(window, monkeypatch):
    from tkinter import messagebox
    view, base = window
    preset = view.selected_saved()
    monkeypatch.setattr(messagebox, 'askyesno', lambda *a, **kw: False)
    view.delete_button.invoke()
    assert view.selected_saved() == preset
    monkeypatch.setattr(messagebox, 'askyesno', lambda *a, **kw: True)
    view.delete_button.invoke()
    assert not view.records
    assert not (base/'saved_profiles'/preset).exists()
    assert len(list((base/'saved_profiles/.deleted').iterdir())) == 1


def test_move_dialog_accepts_a_new_track_and_updates_selection(window, monkeypatch):
    from tkinter import ttk
    view, _ = window
    preset = view.selected_saved()

    def complete_dialog(dialog):
        def descendants(widget):
            for child in widget.winfo_children():
                yield child
                yield from descendants(child)
        widgets = list(descendants(dialog))
        choices = next(widget for widget in widgets if isinstance(widget, ttk.Combobox))
        choices.set('correct_track')
        move = next(widget for widget in widgets
                    if isinstance(widget, ttk.Button) and widget['text'] == 'Move')
        move.invoke()

    monkeypatch.setattr(view.root, 'wait_window', complete_dialog)
    view.move_button.invoke()
    assert view.track.get() == 'correct_track'
    assert view.selected_saved() == preset


def test_busy_run_rejects_selection_for_management(window):
    view, _ = window
    view.busy = True
    with pytest.raises(ValueError, match='Stop the run'):
        view.selected_saved()
    view.refresh()
    assert view.move_button.instate(['disabled'])
    assert view.delete_button.instate(['disabled'])


def test_parameters_view_loads_generated_fields_and_preserves_unrecorded_values(window):
    import json
    view, base = window
    folder = base/'saved_maps/example'
    folder.mkdir(parents=True)
    (folder/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', clockwise=False,
        initial_pose=[0, 0, 0], planning_start=[1, 0, 0])))
    route = base/'generated_paths/example/sprint'
    route.mkdir(parents=True)
    (route/'generation.json').write_text(json.dumps(dict(map_id='example', track_id='track_2',
        map_source='saved_maps/example', generator='straight_sprint', estimated_lap_s=11.123,
        tuning=dict(acceleration=3., friction=1.2, coast_deceleration=1.7, steering_rate=1.2,
                    lidar_obstacle_guard=False))))
    view.refresh()
    snapshot = view.parameter_snapshot()
    before = (route/'generation.json').read_bytes()
    view.tuning_vars['safety_margin'].set(.09)
    view.use_parameters(snapshot)
    assert view.tuning_vars['acceleration'].get() == 3.
    assert view.tuning_vars['safety_margin'].get() == .09
    assert view.tuning_vars['lidar_obstacle_guard'].get() is False
    assert view.generator.get() == 'Straight-line sprint'
    assert view.map_records[view.map_choice.get()] == 'saved_maps/example'
    persisted = json.loads((base/'diagnostics/gui_settings.json').read_text())
    assert persisted['tuning']['friction'] == 1.2
    assert persisted['generator'] == 'straight_sprint'
    reloaded = type(view)(view.root)
    assert reloaded.generator.get() == 'Straight-line sprint'
    assert reloaded.tuning_vars['friction'].get() == 1.2
    assert (route/'generation.json').read_bytes() == before
    view.busy = True
    assert view.parameter_snapshot()['name'] == 'sprint'  # inspection is safe during a run
    with pytest.raises(ValueError, match='active run'):
        view.use_parameters(snapshot)


def test_saved_parameter_dialog_displays_without_altering_archive(window):
    from tkinter import ttk
    view, base = window
    before = {p: p.read_bytes() for p in (base/'saved_profiles').rglob('*') if p.is_file()}
    view.saved_parameters_button.invoke()
    dialogs = [w for w in view.root.winfo_children() if w.winfo_class() == 'Toplevel']
    assert len(dialogs) == 1
    def descendants(widget):
        for child in widget.winfo_children():
            yield child
            yield from descendants(child)
    widgets = list(descendants(dialogs[0]))
    text = next(w for w in widgets if w.winfo_class() == 'Text')
    assert 'not recorded' in text.get('1.0', 'end')
    close = next(w for w in widgets if isinstance(w, ttk.Button) and w['text'] == 'Close')
    close.invoke()
    assert before == {p: p.read_bytes() for p in before}


def test_advisor_runs_in_background_and_waits_for_explicit_load(window, monkeypatch):
    import threading
    from autodrive_roboracer import tuning_advisor
    from test_tuning_advisor import propose, trial, SCOPE
    view, base = window
    view.map_records = {'example': 'saved_maps/example'}
    view.map_choice.set('example')
    view.generator.set('Minimum lap time (multistart)')
    result = dict(propose([trial(acceleration=3.)], SCOPE), report_file='report.json')
    calls, shown = [], []
    def suggest(*args, **kwargs):
        calls.append((args, kwargs))
        return result
    class FakeThread:
        def __init__(self, target, **kwargs):
            self.target = target
        def start(self):
            self.target()
    monkeypatch.setattr(tuning_advisor, 'suggest_next', suggest)
    monkeypatch.setattr(threading, 'Thread', FakeThread)
    monkeypatch.setattr(view, 'show_suggestion', lambda value: shown.append(value))
    before = {key: value.get() for key, value in view.tuning_vars.items()}
    view.suggest_parameters()
    assert view.advisor_busy and view.suggest_button.instate(['disabled'])
    view.poll()
    assert calls == [((base, 'saved_maps/example', 'minimum_time'), dict(current_tuning=before))]
    assert shown == [result] and not view.advisor_busy
    assert before == {key: value.get() for key, value in view.tuning_vars.items()}
    view.use_parameters(result['snapshot'])
    assert view.tuning_vars['acceleration'].get() == 3.15


def test_advisor_failure_releases_button_and_reports_missing_feedback(window, monkeypatch):
    import threading
    from autodrive_roboracer import tuning_advisor
    view, _ = window
    view.map_records = {'example': 'saved_maps/example'}
    view.map_choice.set('example')
    def fail(*args, **kwargs):
        raise ValueError('No completed clean lap')
    class FakeThread:
        def __init__(self, target, **kwargs):
            self.target = target
        def start(self):
            self.target()
    monkeypatch.setattr(tuning_advisor, 'suggest_next', fail)
    monkeypatch.setattr(threading, 'Thread', FakeThread)
    view.suggest_parameters()
    view.poll()
    assert not view.advisor_busy
    assert not view.suggest_button.instate(['disabled'])
    assert 'No completed clean lap' in view.text.get('1.0', 'end')


def test_timeout_values_reach_worker_and_survive_gui_reload(window, monkeypatch):
    import json
    import threading
    view, base = window
    expected = dict(mapping_timeout=450., planning_timeout=600., search_seconds=400., progress_interval=3.)
    for key, value in expected.items():
        view.timeout_vars[key].set(value)
    dispatched = []

    class FakeThread:
        def __init__(self, **kwargs):
            dispatched.append(kwargs)
        def start(self):
            pass

    monkeypatch.setattr(threading, 'Thread', FakeThread)
    view.start('map')
    assert dispatched[0]['args'][-1] == expected
    saved = json.loads((base/'diagnostics/gui_settings.json').read_text())
    assert {key: saved[key] for key in expected} == expected
    assert saved['tuning'] == view.tuning_settings
    reloaded = type(view)(view.root)
    assert {key: var.get() for key, var in reloaded.timeout_vars.items()} == expected


def test_progress_message_updates_log_and_path_canvas(window):
    import json
    view, base = window
    folder = base/'diagnostics/preview'
    folder.mkdir(parents=True)
    (folder/'best_path_so_far.json').write_text(json.dumps(dict(xy=[[0, 0], [2, 0], [1, 1]])))
    view.messages.put(json.dumps(dict(stage='best_path_progress', estimated_lap_s=12.3,
        length_m=46., clearance_m=.21, elapsed_s=10., search_stage='searching',
        checkpoint='/home/autodrive_devkit/src/autodrive_devkit/diagnostics/preview/best_path_so_far.json')))
    view.poll()
    assert '12.300' in view.best_summary.get()
    assert len(view.path_canvas.find_all()) == 1
    assert 'Best validated path: estimated 12.300 s' in view.text.get('1.0', 'end')


def test_invalid_search_budget_does_not_start_a_run(window):
    view, _ = window
    view.timeout_vars['search_seconds'].set(1000.)
    view.start('map')
    assert not view.busy
    assert '75%' in view.messages.get_nowait()


def test_tuning_survives_reload_and_is_dispatched_for_every_generator(window, monkeypatch):
    import threading
    view, _ = window
    selected = dict(safety_margin=.08, localization_margin=.12, maximum_speed=8., maximum_turn_speed=4.,
                    lateral_acceleration=5., friction=.9, grip_fraction=.85,
                    acceleration=1.8, coast_deceleration=1.2, steering_rate=.8,
                    trust_speed_profile=True, lidar_obstacle_guard=False)
    for key, value in selected.items():
        view.tuning_vars[key].set(value)
    dispatched = []

    class FakeThread:
        def __init__(self, **kwargs):
            dispatched.append(kwargs)
        def start(self):
            pass

    monkeypatch.setattr(threading, 'Thread', FakeThread)
    for label in view.generators['values']:
        view.busy = False
        view.generator.set(label)
        view.start('map')
        assert dispatched[-1]['kwargs']['tuning'] == selected
    reloaded = type(view)(view.root)
    assert {key: var.get() for key, var in reloaded.tuning_vars.items()} == selected
    reloaded.restore_tuning()
    from autodrive_roboracer.planning_settings import TUNING_DEFAULTS
    assert {key: var.get() for key, var in reloaded.tuning_vars.items()} == TUNING_DEFAULTS


def test_saved_map_generation_dispatch_and_all_generator_results_are_grouped(window, monkeypatch):
    import json
    import threading
    view, base = window
    source = base/'saved_maps/example'
    source.mkdir(parents=True)
    (source/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', clockwise=False,
        initial_pose=[0, 0, 0], planning_start=[1, 0, 0])))
    for mode in ('original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'):
        folder = base/'generated_paths/example'/mode
        folder.mkdir(parents=True)
        (folder/'generation.json').write_text(json.dumps(dict(map_id='example', generator=mode,
                                                             estimated_lap_s=12., tuning={})))
    view.refresh()
    assert not view.plan_button.instate(['disabled'])
    assert len(view.generated_paths['values']) == 4
    dispatched = []

    class FakeThread:
        def __init__(self, **kwargs):
            dispatched.append(kwargs)
        def start(self):
            pass

    monkeypatch.setattr(threading, 'Thread', FakeThread)
    view.start('plan')
    assert dispatched[-1]['args'][0] == 'plan'
    assert dispatched[-1]['kwargs']['map_source'] == 'saved_maps/example'


def test_selected_map_preview_updates_on_selection_without_docker(window, monkeypatch):
    import json
    import tkinter as tk
    view, base = window
    for name, dimensions in [('first', (100, 60)), ('second', (80, 100))]:
        folder = base/'saved_maps'/name
        folder.mkdir(parents=True)
        # Exercise the preview, not Tk's native PNG encoder (unstable when used
        # repeatedly alongside dialog lifecycle tests on Windows).
        width, height = dimensions
        (folder/'map image.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+
                                           (b'\0'*6+b'\xff'*(width-6))*height)
        (folder/'map.yaml').write_text('image: "map image.pgm"\nresolution: 0.05\norigin:\n- 0\n- 0\n- 0\n')
        (folder/'map.json').write_text(json.dumps(dict(map_id=name, name=name, track_id='track_2',
            source='diagnostics/'+name, map_file='map.yaml', clockwise=False,
            initial_pose=[1, 1, 0], planning_start=[1, 1, 0])))
    view.refresh()
    # Native combobox virtual-event delivery is inconsistent for unmapped
    # Windows widgets. Exercise the same mapped state as an actual user click.
    view.root.deiconify()
    view.root.update()
    for name, dimensions in [('first', (100, 60)), ('second', (80, 100))]:
        label = next(label for label, source in view.map_records.items() if source == 'saved_maps/'+name)
        view.map_choice.set(label)
        view.maps.event_generate('<<ComboboxSelected>>')
        view.root.update_idletasks()
        assert view._map_original is not None, view.map_summary.get()
        assert (view._map_original.width(), view._map_original.height()) == dimensions
        assert view.map_canvas.find_withtag('map_raster')
        assert view.map_canvas.find_withtag('map_start')
        assert 'Saved copy available' in view.map_summary.get()
        assert view.preview_tabs.select() == str(view.map_preview_tab)
    view.track.set('track_1')
    view.refresh()
    assert not view.map_canvas.find_all()
    assert view._map_original is None


def test_run_generated_is_separate_and_dispatches_selected_record(window, monkeypatch):
    import json
    import threading
    view, base = window
    assert view.run_generated_button.instate(['disabled'])
    folder = base/'saved_maps/example'
    folder.mkdir(parents=True)
    (folder/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', clockwise=False,
        initial_pose=[0, 0, 0], planning_start=[1, 0, 0])))
    route = base/'generated_paths/example/sprint'
    route.mkdir(parents=True)
    (route/'generation.json').write_text(json.dumps(dict(map_id='example', track_id='track_2',
        generator='straight_sprint', estimated_lap_s=12., tuning={})))
    view.refresh()
    assert not view.run_generated_button.instate(['disabled'])
    dispatched = []

    class FakeThread:
        def __init__(self, **kwargs):
            dispatched.append(kwargs)
        def start(self):
            pass

    monkeypatch.setattr(threading, 'Thread', FakeThread)
    view.run_generated_button.invoke()
    assert dispatched[-1]['args'][0] == 'run-generated'
    assert dispatched[-1]['kwargs']['generated_path'] == 'generated_paths/example/sprint'
    assert view.run_generated_button.instate(['disabled'])
    view.messages.put(None)
    view.poll()
    assert not view.run_generated_button.instate(['disabled'])


def test_delete_generated_confirms_and_refreshes_without_touching_verified_paths(window, monkeypatch):
    import json
    from tkinter import messagebox
    view, base = window
    verified = {file: file.read_bytes() for file in (base/'saved_profiles').rglob('*') if file.is_file()}
    folder = base/'saved_maps/example'
    folder.mkdir(parents=True)
    (folder/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', clockwise=False,
        initial_pose=[0, 0, 0], planning_start=[1, 0, 0])))
    route = base/'generated_paths/example/candidate'
    route.mkdir(parents=True)
    (route/'generation.json').write_text(json.dumps(dict(map_id='example', track_id='track_2',
        generator='original', estimated_lap_s=12.)))
    view.refresh()
    assert not view.delete_generated_button.instate(['disabled'])
    monkeypatch.setattr(messagebox, 'askyesno', lambda *a, **kw: False)
    view.delete_generated_button.invoke()
    assert route.exists() and view.generated_records
    monkeypatch.setattr(messagebox, 'askyesno', lambda *a, **kw: True)
    view.delete_generated_button.invoke()
    assert not route.exists() and not view.generated_records
    assert view.delete_generated_button.instate(['disabled'])
    assert view.run_generated_button.instate(['disabled'])
    assert len(list((route.parent/'.deleted').iterdir())) == 1
    assert {file: file.read_bytes() for file in verified} == verified

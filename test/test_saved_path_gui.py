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

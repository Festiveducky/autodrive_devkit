#!/usr/bin/env python3
"""Simple host launcher: python racing_gui.py (or --cli list/map/run/stop)."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import urllib.request
from autodrive_roboracer.planning_settings import TUNING_DEFAULTS, TUNING_LABELS, validate_tuning


ROOT = Path(__file__).resolve().parent
CONTAINER = 'roboracer-feature1-live'
BASE = '/home/autodrive_devkit/src/autodrive_devkit'
WRAPPER = BASE+'/scripts/racing_control.sh'
ARCHIVE_SHA = '1a69a6db1473e4c2cabe34e3fd38186fcde3f5bacf00e5e9fcfa0b6b43263303'
GENERATORS = {'Original (minimum curvature + lap time)': 'original',
              'Straight-line sprint': 'straight_sprint',
              'Minimum lap time (multistart)': 'minimum_time',
              'Nonlinear optimal control (periodic lap)': 'nonlinear_ocp'}
MAPPING_MODES = {'Wall follower (right wall)': 'wall_follow',
                 'Follow the gap (no straight preference)': 'follow_gap',
                 'SLAM explorer (experimental)': 'slam_explorer'}
TIMEOUT_DEFAULTS = dict(mapping_timeout=300., planning_timeout=900., search_seconds=600.,
                        progress_interval=10.)


def validate_timeouts(values):
    result = {key: float(values[key]) for key in TIMEOUT_DEFAULTS}
    if any(not math.isfinite(value) or value <= 0 for value in result.values()):
        raise ValueError('Timeouts and progress interval must be positive seconds.')
    if result['planning_timeout'] < 10:
        raise ValueError('Planning timeout must be at least 10 seconds.')
    if result['search_seconds'] > .75*result['planning_timeout']:
        raise ValueError('Search budget must be at most 75% of planning timeout; leave time to save results.')
    return result


def docker(*args):
    return ['docker', *args]


def run(args, log=print, check=True):
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, encoding='utf-8', errors='replace',
                               creationflags=(subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0))
    lines = []
    for line in process.stdout:
        lines.append(line)
        if len(lines) > 1000:
            del lines[:500]
        log(line.rstrip())
    code = process.wait()
    if check and code:
        raise RuntimeError('Command failed ('+str(code)+'): '+' '.join(args[:4]))
    return code, ''.join(lines)


def prepare(mapping, log):
    code, _ = run(docker('info', '--format', '{{.ServerVersion}}'), log, check=False)
    if code:
        candidates = [
            Path(os.environ.get('LOCALAPPDATA', ''))/'Programs/DockerDesktop/Docker Desktop.exe',
            Path(os.environ.get('ProgramFiles', 'C:/Program Files'))/'Docker/Docker/Docker Desktop.exe',
        ]
        desktop = next((p for p in candidates if p.is_file()), None)
        if desktop is None:
            raise RuntimeError('Start Docker Desktop, then try again.')
        subprocess.Popen([str(desktop)], creationflags=subprocess.CREATE_NO_WINDOW)
        log('Waiting for Docker Desktop...')
        for _ in range(60):
            time.sleep(2)
            if run(docker('info', '--format', '{{.ServerVersion}}'), lambda s: None, False)[0] == 0:
                break
        else:
            raise RuntimeError('Docker did not become ready in two minutes.')
    code, text = run(docker('inspect', '--format', '{{.State.Running}}', CONTAINER),
                     lambda s: None, False)
    if code:
        run(docker('run', '-d', '--platform', 'linux/amd64', '--name', CONTAINER,
                   '-p', '4567:4567', '-v', str(ROOT)+':'+BASE, '--entrypoint',
                   '/bin/bash', 'penn-challenge', '-c', 'sleep infinity'), log)
    elif text.strip() != 'true':
        run(docker('start', CONTAINER), log)
    # Check this container's source bind, not unrelated Docker containers/apps.
    _, mounted = run(docker('exec', CONTAINER, 'cat', BASE+'/racing_gui.py'), lambda s: None)
    if mounted != Path(__file__).read_text(encoding='utf-8'):
        raise RuntimeError('The task container is mounted to a different checkout.')
    if mapping and run(docker('exec', CONTAINER, 'test', '-f',
                              '/tmp/slam_edge_ws/install/local_setup.bash'), lambda s: None, False)[0]:
        archive = ROOT/'diagnostics/cache/slam-toolbox-2.6.10.tar.gz'
        archive.parent.mkdir(parents=True, exist_ok=True)
        if not archive.exists() or hashlib.sha256(archive.read_bytes()).hexdigest() != ARCHIVE_SHA:
            log('Downloading the pinned SLAM source (first setup only)...')
            urllib.request.urlretrieve(
                'https://codeload.github.com/SteveMacenski/slam_toolbox/tar.gz/refs/tags/2.6.10',
                archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != ARCHIVE_SHA:
            raise RuntimeError('SLAM archive checksum mismatch')
        run(docker('cp', str(archive), CONTAINER+':/tmp/slam-toolbox-2.6.10.tar.gz'), log)
    run(docker('exec', CONTAINER, 'bash', WRAPPER, 'build'), log)


def execute(action, track='track_2', preset='13p26s_20261027', laps=3, log=print,
            cancelled=None, generator='original', timeouts=None, map_source='', tuning=None,
            generated_path='', mapping_mode='wall_follow', calibration_speed=3.):
    if generator not in GENERATORS.values():
        raise ValueError('Unknown path generator')
    if mapping_mode not in MAPPING_MODES.values():
        raise ValueError('Unknown mapping controller')
    settings = validate_timeouts(timeouts or TIMEOUT_DEFAULTS)
    tuning = validate_tuning(tuning)
    if action in ('map', 'run', 'run-generated', 'plan', 'save-map', 'calibrate'):
        prepare(action == 'map', log)
        if cancelled is not None and cancelled.is_set():
            log('Start cancelled during setup; no driving stack was launched.')
            return
    args = docker('exec', '-i', CONTAINER, 'bash', WRAPPER, action)
    if action in ('map', 'run', 'run-generated', 'plan', 'save-map', 'calibrate'):
        args += ['--track', track, '--preset', preset, '--laps', str(laps)]
        args += ['--generator', generator]
        if action == 'map':
            args += ['--mapping-mode', mapping_mode]
        if action == 'calibrate':
            args += ['--calibration-speed', str(calibration_speed)]
        args += ['--map-source', map_source, '--tuning-json', json.dumps(tuning)]
        if action == 'run-generated':
            args += ['--generated-path', generated_path]
        for key, value in settings.items():
            args += ['--'+key.replace('_', '-'), str(value)]
    run(args, log)


class RacingWindow:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk
        self.root = root
        root.title('RoboRacer')
        self.messages = queue.Queue()
        self.busy = False
        self.advisor_busy = False
        self.cancelled = threading.Event()
        self.track = tk.StringVar(value='track_2')
        self.preset = tk.StringVar()
        self.laps = tk.IntVar(value=3)
        self.generator = tk.StringVar(value=next(iter(GENERATORS)))
        self.mapping_mode = tk.StringVar(value=next(iter(MAPPING_MODES)))
        self.calibration_speed = tk.DoubleVar(value=3.)
        self.timeout_settings = dict(TIMEOUT_DEFAULTS)
        self.tuning_settings = dict(TUNING_DEFAULTS)
        settings_file = ROOT/'diagnostics/gui_settings.json'
        if settings_file.exists():
            try:
                saved_settings = json.loads(settings_file.read_text(encoding='utf-8'))
                self.timeout_settings = validate_timeouts({**TIMEOUT_DEFAULTS, **saved_settings})
                self.tuning_settings = validate_tuning(saved_settings.get('tuning'))
                restored_mapping = next((label for label, value in MAPPING_MODES.items()
                                         if value == saved_settings.get('mapping_mode')), None)
                if restored_mapping:
                    self.mapping_mode.set(restored_mapping)
                restored_generator = next((label for label, value in GENERATORS.items()
                                           if value == saved_settings.get('generator')), None)
                if restored_generator:
                    self.generator.set(restored_generator)
            except (ValueError, KeyError, TypeError):
                pass
        self.timeout_vars = {key: tk.DoubleVar(value=value) for key, value in self.timeout_settings.items()}
        self.tuning_vars = {key: (tk.BooleanVar(value=value) if isinstance(value, bool) else tk.DoubleVar(value=value))
                            for key, value in self.tuning_settings.items()}
        self.map_choice, self.generated_choice = tk.StringVar(), tk.StringVar()
        frame = ttk.Frame(root, padding=12)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Track name (use a new name when switching tracks)').grid(
            row=0, column=0, columnspan=3, sticky='w')
        self.tracks = ttk.Combobox(frame, textvariable=self.track)
        self.tracks.grid(row=1, column=0, columnspan=3, sticky='ew', pady=4)
        ttk.Label(frame, text='Verified saved lap (measured)').grid(row=2, column=0, sticky='w')
        self.saved_parameters_button = ttk.Button(frame, text='Saved lap parameters…',
                                                  command=lambda: self.view_parameters(True))
        self.saved_parameters_button.grid(row=2, column=2, sticky='e')
        self.presets = ttk.Combobox(frame, textvariable=self.preset, state='readonly', width=62)
        self.presets.grid(row=3, column=0, columnspan=3, sticky='ew', pady=4)
        ttk.Label(frame, text='Laps (0 = continuous)').grid(row=4, column=0, sticky='w')
        ttk.Spinbox(frame, from_=0, to=100, textvariable=self.laps, width=6).grid(row=4, column=1)
        mapping_controls = ttk.Frame(frame)
        mapping_controls.grid(row=4, column=2, sticky='ew')
        ttk.Label(mapping_controls, text='Mapping driver').pack(side='left')
        self.mapping_modes = ttk.Combobox(mapping_controls, textvariable=self.mapping_mode,
                                         state='readonly', values=list(MAPPING_MODES), width=38)
        self.mapping_modes.pack(side='left', fill='x', expand=True, padx=(6, 0))
        self.mapping_modes.bind('<<ComboboxSelected>>', lambda e: self.save_mapping_mode())
        self.map_button = ttk.Button(frame, text='Map and race', command=lambda: self.start('map'))
        self.map_button.grid(row=5, column=0, pady=10, sticky='ew')
        self.run_button = ttk.Button(frame, text='Run saved', command=lambda: self.start('run'))
        self.run_button.grid(row=5, column=1, pady=10, sticky='ew')
        ttk.Button(frame, text='Stop', command=self.stop).grid(row=5, column=2, sticky='ew')
        utility_actions = ttk.Frame(frame)
        utility_actions.grid(row=6, column=0, sticky='ew')
        ttk.Button(utility_actions, text='Refresh saved laps', command=self.refresh).pack(side='left')
        self.calibration_button = ttk.Button(utility_actions, text='Calibrate 3 m/s',
                                             command=lambda: self.start_calibration(3.))
        self.calibration_button.pack(side='left', padx=(6, 0))
        self.calibration4_button = ttk.Button(utility_actions, text='Calibrate 4 m/s',
                                              command=lambda: self.start_calibration(4.))
        self.calibration4_button.pack(side='left', padx=(6, 0))
        self.move_button = ttk.Button(frame, text='Move saved…', command=self.move_saved)
        self.move_button.grid(row=6, column=1, sticky='ew')
        self.delete_button = ttk.Button(frame, text='Delete saved…', command=self.delete_saved)
        self.delete_button.grid(row=6, column=2, sticky='ew')
        generator_actions = ttk.Frame(frame)
        generator_actions.grid(row=7, column=0, sticky='w')
        ttk.Label(generator_actions, text='Path generator').pack(side='left')
        self.suggest_button = ttk.Button(generator_actions, text='Suggest next settings…',
                                         command=self.suggest_parameters)
        self.suggest_button.pack(side='left', padx=(6, 0))
        self.generators = ttk.Combobox(frame, textvariable=self.generator, state='readonly',
                                      values=list(GENERATORS), width=43)
        self.generators.grid(row=7, column=1, columnspan=2, sticky='ew')
        limits = ttk.LabelFrame(frame, text='Timeouts / progress (seconds)', padding=6)
        limits.grid(row=8, column=0, columnspan=3, sticky='ew', pady=6)
        for column, (key, label) in enumerate((('mapping_timeout', 'Mapping timeout'),
                ('planning_timeout', 'Planning timeout'), ('search_seconds', 'Search budget'),
                ('progress_interval', 'Progress every'))):
            ttk.Label(limits, text=label).grid(row=0, column=column, sticky='w')
            ttk.Spinbox(limits, from_=1, to=3600, textvariable=self.timeout_vars[key], width=12).grid(
                row=1, column=column, sticky='ew', padx=(0, 8))
            limits.columnconfigure(column, weight=1)
        tuning = ttk.LabelFrame(frame, text='Safety / speed — applies to all generators', padding=6)
        tuning.grid(row=9, column=0, columnspan=3, sticky='ew')
        for index, (key, label) in enumerate(TUNING_LABELS.items()):
            row, column = (index//5)*2, index % 5
            ttk.Label(tuning, text=label).grid(row=row, column=column, sticky='w')
            ttk.Entry(tuning, textvariable=self.tuning_vars[key], width=12).grid(
                row=row+1, column=column, sticky='ew', padx=(0, 6))
            tuning.columnconfigure(column, weight=1)
        ttk.Button(tuning, text='Restore defaults', command=self.restore_tuning).grid(row=4, column=4)
        ttk.Checkbutton(tuning, text='Trust planned speed profile',
                        variable=self.tuning_vars['trust_speed_profile']).grid(row=4, column=0, columnspan=2, sticky='w')
        ttk.Checkbutton(tuning, text='Enable LiDAR obstacle guard',
                        variable=self.tuning_vars['lidar_obstacle_guard']).grid(row=4, column=2, columnspan=2, sticky='w')
        ttk.Label(frame, text='Map for this track').grid(row=10, column=0, sticky='w')
        self.maps = ttk.Combobox(frame, textvariable=self.map_choice, state='readonly', width=62)
        self.maps.grid(row=10, column=1, columnspan=2, sticky='ew', pady=3)
        self.maps.bind('<<ComboboxSelected>>', lambda e: self.refresh_generated())
        self.save_map_button = ttk.Button(frame, text='Save selected map', command=lambda: self.start('save-map'))
        self.save_map_button.grid(row=11, column=0, sticky='ew')
        self.plan_button = ttk.Button(frame, text='Generate path from map', command=lambda: self.start('plan'))
        self.plan_button.grid(row=11, column=1, sticky='ew')
        self.generated_parameters_button = ttk.Button(frame, text='Generated parameters…',
                                                      command=lambda: self.view_parameters(False))
        self.generated_parameters_button.grid(row=11, column=2, sticky='ew')
        ttk.Label(frame, text='Generated paths (model time)').grid(row=12, column=0, sticky='w')
        self.generated_paths = ttk.Combobox(frame, textvariable=self.generated_choice, state='readonly')
        self.generated_paths.grid(row=12, column=1, sticky='ew', pady=3)
        self.generated_paths.bind('<<ComboboxSelected>>', lambda e: self.preview_generated())
        generated_actions = ttk.Frame(frame)
        generated_actions.grid(row=12, column=2, sticky='ew')
        self.run_generated_button = ttk.Button(generated_actions, text='Run generated path',
                                                command=lambda: self.start('run-generated'))
        self.run_generated_button.pack(side='left', fill='x', expand=True)
        self.delete_generated_button = ttk.Button(generated_actions, text='Delete…',
                                                   command=self.delete_generated)
        self.delete_generated_button.pack(side='left', padx=(4, 0))
        ttk.Label(frame, text='Reset Unity → Autonomous → Connect when the bridge starts. Run saved uses archived settings.\n'
                  'Maps save automatically during mapping or path generation; use Save selected map to keep an older recording.').grid(
                      row=13, column=0, columnspan=3, sticky='w', pady=4)
        self.text = tk.Text(frame, width=88, height=10, state='disabled')
        self.text.grid(row=14, column=0, columnspan=2, sticky='nsew')
        self.preview_tabs = ttk.Notebook(frame)
        self.preview_tabs.grid(row=14, column=2, sticky='nsew', padx=(6, 0))
        self.map_preview_tab = ttk.Frame(self.preview_tabs, padding=4)
        preview = ttk.Frame(self.preview_tabs, padding=4)
        self.path_preview_tab = preview
        self.preview_tabs.add(self.map_preview_tab, text='Selected map')
        self.preview_tabs.add(preview, text='Best path')
        self.map_summary = tk.StringVar(value='Select a map to preview it.')
        ttk.Label(self.map_preview_tab, textvariable=self.map_summary, wraplength=240).pack(fill='x')
        self.map_canvas = tk.Canvas(self.map_preview_tab, width=240, height=160,
                                    background='#e8edf2', highlightthickness=0)
        self.map_canvas.pack(fill='both', expand=True)
        self.map_canvas.bind('<Configure>', lambda e: self.draw_selected_map())
        self._map_original = self._map_photo = self._map_metadata = self._map_item = None
        self.best_summary = tk.StringVar(value='Waiting for planning…')
        ttk.Label(preview, textvariable=self.best_summary, wraplength=240).pack(fill='x')
        self.path_canvas = tk.Canvas(preview, width=240, height=160, background='#f5f6f8', highlightthickness=0)
        self.path_canvas.pack(fill='both', expand=True)
        frame.rowconfigure(14, weight=1)
        for column in range(3):
            frame.columnconfigure(column, weight=1)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.tracks.bind('<<ComboboxSelected>>', lambda e: self.refresh())
        self.tracks.bind('<Return>', lambda e: self.refresh())
        self.refresh()
        self.poll()

    def save_mapping_mode(self):
        settings_file = ROOT/'diagnostics/gui_settings.json'
        settings_file.parent.mkdir(parents=True, exist_ok=True)
        saved = json.loads(settings_file.read_text(encoding='utf-8')) if settings_file.exists() else {}
        saved['mapping_mode'] = MAPPING_MODES[self.mapping_mode.get()]
        temporary = settings_file.with_suffix('.tmp')
        temporary.write_text(json.dumps(saved, indent=2)+'\n', encoding='utf-8')
        temporary.replace(settings_file)

    def refresh(self):
        self.records = {}
        tracks = set()
        for file in sorted((ROOT/'saved_profiles').glob('*/manifest.json')):
            if file.parent.name.startswith('.'):
                continue
            row = json.loads(file.read_text(encoding='utf-8'))
            tracks.add(row.get('track_id', 'unknown'))
            if row.get('track_id') == self.track.get():
                label = f"{row['best_unity_lap_s']:.4f} s — {file.parent.name}"
                self.records[label] = file.parent.name
        from autodrive_roboracer.map_library import list_maps
        maps = list_maps(ROOT)
        tracks.update(item['track_id'] for item in maps)
        self.tracks['values'] = sorted(tracks)
        self.map_records = {item['name']+' — '+item['source'].split('/')[0]: item['source']
                            for item in maps if item['track_id'] == self.track.get()}
        self.maps['values'] = sorted(self.map_records, reverse=True)
        if self.map_choice.get() not in self.map_records:
            self.map_choice.set(self.maps['values'][0] if self.map_records else '')
        map_state = ['!disabled'] if self.map_records and not self.busy else ['disabled']
        self.plan_button.state(map_state)
        self.save_map_button.state(map_state)
        self.refresh_generated()
        labels = sorted(self.records, key=lambda key: float(key.split()[0]))
        self.presets['values'] = labels
        if self.preset.get() not in labels:
            self.preset.set(labels[0] if labels else '')
        state = ['!disabled'] if labels and not self.busy else ['disabled']
        self.move_button.state(state)
        self.delete_button.state(state)
        self.saved_parameters_button.state(['!disabled'] if labels else ['disabled'])

    def restore_tuning(self):
        for key, value in TUNING_DEFAULTS.items():
            self.tuning_vars[key].set(value)

    def refresh_generated(self):
        from autodrive_roboracer.map_library import list_generated
        source = self.map_records.get(self.map_choice.get())
        rows = list_generated(ROOT, source) if source else []
        self.generated_records = {f"{row['estimated_lap_s']:.3f} s | {row['generator']} | {Path(row['directory']).name}": row
                                  for row in rows}
        labels = sorted(self.generated_records, key=lambda label: float(label.split()[0]))
        self.generated_paths['values'] = labels
        if self.generated_choice.get() not in labels:
            self.generated_choice.set(labels[0] if labels else '')
        self.run_generated_button.state(['!disabled'] if labels and not self.busy else ['disabled'])
        self.delete_generated_button.state(['!disabled'] if labels and not self.busy else ['disabled'])
        self.generated_parameters_button.state(['!disabled'] if labels else ['disabled'])
        self.suggest_button.state(['!disabled'] if source and not self.busy and not self.advisor_busy else ['disabled'])
        self.preview_selected_map(source)

    def suggest_parameters(self):
        from autodrive_roboracer.tuning_advisor import suggest_next
        if self.busy or self.advisor_busy:
            return
        source = self.map_records.get(self.map_choice.get())
        if not source:
            self.messages.put('Select a saved map first.')
            return
        generator = GENERATORS[self.generator.get()]
        try:
            current_tuning = validate_tuning({key: value.get() for key, value in self.tuning_vars.items()})
        except Exception as exc:
            self.messages.put('Cannot suggest settings: '+str(exc))
            return
        self.advisor_busy = True
        self.suggest_button.state(['disabled'])
        self.messages.put('Comparing measured outcomes for the selected map and generator…')

        def work():
            try:
                self.messages.put(('tuning_suggestion', suggest_next(ROOT, source, generator,
                                                                   current_tuning=current_tuning)))
            except Exception as exc:
                self.messages.put(('tuning_suggestion_error', str(exc)))

        threading.Thread(target=work, daemon=True).start()

    def show_suggestion(self, result):
        from autodrive_roboracer.tuning_advisor import suggestion_text
        self.parameter_dialog(result['snapshot'], suggestion_text(result), title='Suggested next parameter trial')

    def parameter_snapshot(self, verified=False):
        from autodrive_roboracer.path_settings import read_path_settings
        if verified:
            preset = self.records.get(self.preset.get())
            if not preset:
                raise ValueError('Select a saved lap first.')
            directory = ROOT/'saved_profiles'/preset
        else:
            row = self.generated_records.get(self.generated_choice.get())
            if not row:
                raise ValueError('Select a generated path first.')
            directory = row['directory']
        return read_path_settings(ROOT, directory, verified=verified)

    def use_parameters(self, snapshot):
        if self.busy:
            raise ValueError('Wait for the active run to finish before loading tuning settings.')
        settings = validate_timeouts(dict(
            {key: value.get() for key, value in self.timeout_vars.items()},
            **{key: value for key, value in snapshot['planning_settings'].items() if key in self.timeout_vars}))
        tuning = validate_tuning(dict(
            {key: value.get() for key, value in self.tuning_vars.items()}, **snapshot['tuning']))
        generator = next((label for label, value in GENERATORS.items() if value == snapshot['generator']), None)
        for key, value in snapshot['tuning'].items():
            self.tuning_vars[key].set(value)
        if generator:
            self.generator.set(generator)
        for key, value in settings.items():
            self.timeout_vars[key].set(value)
        if snapshot.get('track_id'):
            self.track.set(snapshot['track_id'])
        self.refresh()
        map_label = next((label for label, source in self.map_records.items()
                          if source == snapshot['map_source']), '')
        self.map_choice.set(map_label)
        self.refresh_generated()
        # Persist the reusable fields through the existing settings mechanism.
        settings_file = ROOT/'diagnostics/gui_settings.json'
        settings_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = settings_file.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(settings, tuning=tuning,
                                             generator=GENERATORS[self.generator.get()],
                                             mapping_mode=MAPPING_MODES[self.mapping_mode.get()], calibration_speed=self.calibration_speed.get()), indent=2)+'\n', encoding='utf-8')
        temporary.replace(settings_file)
        message = 'Loaded tuning from '+snapshot['name']+'. Adjust values, then Generate path from map.'
        if snapshot['missing']:
            message += ' Unrecorded fields kept current values: '+', '.join(snapshot['missing'])+'.'
        if not map_label:
            message += ' Original map unavailable in this list; select the matching map before generating.'
        self.messages.put(message)

    def view_parameters(self, verified=False):
        from tkinter import messagebox
        from autodrive_roboracer.path_settings import settings_text
        try:
            snapshot = self.parameter_snapshot(verified)
            self.parameter_dialog(snapshot, settings_text(snapshot))
        except Exception as exc:
            messagebox.showerror('Path parameters', str(exc), parent=self.root)

    def parameter_dialog(self, snapshot, body, title='Recorded path parameters'):
        import tkinter as tk
        from tkinter import ttk, messagebox
        try:
            dialog = tk.Toplevel(self.root)
            dialog.title(title)
            dialog.geometry('780x620')
            frame = ttk.Frame(dialog, padding=10)
            frame.pack(fill='both', expand=True)
            text_frame = ttk.Frame(frame)
            text_frame.pack(fill='both', expand=True)
            text = tk.Text(text_frame, wrap='word')
            scroll = ttk.Scrollbar(text_frame, command=text.yview)
            text.configure(yscrollcommand=scroll.set)
            scroll.pack(side='right', fill='y')
            text.pack(side='left', fill='both', expand=True)
            text.insert('1.0', body)
            text.configure(state='disabled')

            def load():
                try:
                    self.use_parameters(snapshot)
                    dialog.destroy()
                except Exception as exc:
                    messagebox.showerror('Load path parameters', str(exc), parent=dialog)

            buttons = ttk.Frame(frame)
            buttons.pack(fill='x', pady=(8, 0))
            ttk.Button(buttons, text='Use these settings', command=load).pack(side='left')
            ttk.Button(buttons, text='Close', command=dialog.destroy).pack(side='right')
        except Exception as exc:
            messagebox.showerror('Path parameters', str(exc), parent=self.root)

    def preview_selected_map(self, source):
        import tkinter as tk
        from autodrive_roboracer.map_library import describe_source, saved_map_copy
        from autodrive_roboracer.map_preview import read_preview_metadata
        self.map_canvas.delete('all')
        self._map_original = self._map_photo = self._map_metadata = self._map_item = None
        self.preview_tabs.select(self.map_preview_tab)
        if not source:
            self.map_summary.set('Select a map to preview it.')
            return
        try:
            item = describe_source(ROOT, source)
            metadata = read_preview_metadata(item['map_file'])
            raster = tk.PhotoImage(master=self.root, file=str(metadata['image']))
            self._map_original, self._map_metadata, self._map_item = raster, metadata, item
            saved = ('Saved copy available · orange dot = recorded start' if saved_map_copy(ROOT, source)
                     else 'Recording only · Save selected map keeps a separate copy')
            self.map_summary.set(f"{raster.width()*metadata['resolution']:.1f} × "
                                 f"{raster.height()*metadata['resolution']:.1f} m · "
                                 f"{'clockwise' if item['clockwise'] else 'counterclockwise'}\n{saved}")
            self.draw_selected_map()
        except (OSError, ValueError, KeyError, tk.TclError) as exc:
            self.map_summary.set('Map preview unavailable: '+str(exc))

    def draw_selected_map(self):
        if self._map_original is None:
            return
        from autodrive_roboracer.map_preview import world_to_image
        width, height = max(240, self.map_canvas.winfo_width()), max(160, self.map_canvas.winfo_height())
        raster = self._map_original
        divisor = max(1, math.ceil(max(raster.width()/max(1, width-16), raster.height()/max(1, height-16))))
        multiplier = max(1, int(min((width-16)/raster.width(), (height-16)/raster.height()))) if divisor == 1 else 1
        self._map_photo = raster.subsample(divisor, divisor).zoom(multiplier, multiplier)
        x, y = (width-self._map_photo.width())/2, (height-self._map_photo.height())/2
        self.map_canvas.delete('all')
        self.map_canvas.create_image(x, y, image=self._map_photo, anchor='nw', tags='map_raster')
        px, py = world_to_image(self._map_item['initial_pose'], self._map_metadata, raster.height())
        if 0 <= px < raster.width() and 0 <= py < raster.height():
            px, py = x+px*multiplier/divisor, y+py*multiplier/divisor
            self.map_canvas.create_oval(px-3, py-3, px+3, py+3, fill='#e08721', outline='white', tags='map_start')

    def preview_generated(self):
        row = self.generated_records.get(self.generated_choice.get())
        if row:
            self.preview_tabs.select(self.path_preview_tab)
            folder = Path(row['directory'])
            checkpoint = folder/'best_path_so_far.json'
            report = json.loads((folder/'report.json').read_text(encoding='utf-8'))
            if checkpoint.exists():
                self.show_best_path(dict(estimated_lap_s=row['estimated_lap_s'],
                    length_m=report['path_length_m'], clearance_m=report['validation']['minimum_footprint_clearance_m'],
                    checkpoint=BASE+'/'+checkpoint.relative_to(ROOT).as_posix()))
            self.messages.put('Generated path: '+str(folder)+' (planned path; verified laps are listed separately).')

    def delete_generated(self):
        from tkinter import messagebox
        from autodrive_roboracer.map_library import delete_generated
        try:
            if self.busy:
                raise ValueError('Stop the run and wait for it to finish before deleting generated paths.')
            row = self.generated_records.get(self.generated_choice.get())
            if not row:
                raise ValueError('Select a generated path first.')
            if row.get('track_id') != self.track.get():
                raise ValueError('Refresh generated paths after changing the track name.')
            if not messagebox.askyesno('Delete generated path',
                    'Delete the selected generated path?\n\n'+self.generated_choice.get()+
                    '\n\nA recoverable copy is kept. Verified saved laps and the saved map are preserved.',
                    parent=self.root):
                return
            result = delete_generated(ROOT, Path(row['directory']).relative_to(ROOT).as_posix(),
                                      self.track.get())
            self.messages.put('Deleted generated path. Recoverable copy: '+result['trash'])
            self.best_summary.set('Waiting for planning…')
            self.path_canvas.delete('all')
            self.refresh_generated()
        except Exception as exc:
            messagebox.showerror('Delete generated path', str(exc), parent=self.root)

    def selected_saved(self):
        if self.busy:
            raise ValueError('Stop the run and wait for it to finish before editing saved paths.')
        preset = self.records.get(self.preset.get(), '')
        if not preset:
            raise ValueError('Select a saved lap first')
        manifest = json.loads((ROOT/'saved_profiles'/preset/'manifest.json').read_text(encoding='utf-8'))
        if manifest['track_id'] != self.track.get():
            raise ValueError('Refresh saved laps after changing the track name')
        return preset

    def edit_saved(self, preset, *, track=None, delete=False):
        from autodrive_roboracer.race_presets import manage_saved_path
        result = manage_saved_path(ROOT/'saved_profiles', preset, track=track, delete=delete)
        if delete:
            self.messages.put('Deleted '+preset+'. Recoverable copy: '+result['trash'])
        else:
            self.track.set(track)
            self.messages.put('Moved '+preset+' to '+track+'.')
        self.refresh()
        if not delete:
            for label, identity in self.records.items():
                if identity == preset:
                    self.preset.set(label)
                    break

    def move_saved(self):
        import tkinter as tk
        from tkinter import ttk, messagebox
        try:
            preset = self.selected_saved()
        except Exception as exc:
            messagebox.showerror('Move saved path', str(exc), parent=self.root)
            return
        dialog = tk.Toplevel(self.root)
        dialog.title('Move saved path')
        dialog.transient(self.root)
        dialog.grab_set()
        frame = ttk.Frame(dialog, padding=12)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Move '+preset+'\nfrom '+self.track.get()+' to track:').pack(anchor='w')
        destination = tk.StringVar(value=self.track.get())
        choices = ttk.Combobox(frame, textvariable=destination, values=self.tracks['values'], width=48)
        choices.pack(fill='x', pady=8)
        ttk.Label(frame, text='Select an existing track or type a new track name.').pack(anchor='w')

        def apply():
            try:
                self.edit_saved(preset, track=destination.get().strip())
            except Exception as exc:
                messagebox.showerror('Move saved path', str(exc), parent=dialog)
                return
            dialog.destroy()

        buttons = ttk.Frame(frame)
        buttons.pack(fill='x', pady=(10, 0))
        ttk.Button(buttons, text='Move', command=apply).pack(side='left')
        ttk.Button(buttons, text='Cancel', command=dialog.destroy).pack(side='right')
        dialog.bind('<Return>', lambda e: apply())
        dialog.bind('<Escape>', lambda e: dialog.destroy())
        choices.focus_set()
        self.root.wait_window(dialog)

    def delete_saved(self):
        from tkinter import messagebox
        try:
            preset = self.selected_saved()
            confirmed = messagebox.askyesno(
                'Delete saved path', 'Delete '+preset+' from '+self.track.get()+'?\n\n'
                'It will be removed from saved laps. A recoverable copy is kept in saved_profiles/.deleted.',
                parent=self.root)
            if confirmed:
                self.edit_saved(preset, delete=True)
        except Exception as exc:
            messagebox.showerror('Delete saved path', str(exc), parent=self.root)

    def worker(self, action, track, preset, laps, generator='original', timeouts=None,
               map_source='', tuning=None, generated_path='', mapping_mode='wall_follow', calibration_speed=3.):
        try:
            execute(action, track, preset, laps, self.messages.put, self.cancelled, generator, timeouts,
                    map_source, tuning, generated_path, mapping_mode, calibration_speed)
        except Exception as exc:
            self.messages.put('ERROR: '+str(exc))
        finally:
            if action in ('map', 'run', 'run-generated', 'plan', 'save-map', 'calibrate'):
                self.messages.put(None)

    def start_calibration(self, speed):
        if self.busy:
            return
        self.calibration_speed.set(speed)
        self.start('calibrate')

    def start(self, action):
        if self.busy:
            return
        try:
            calibration_speed = float(self.calibration_speed.get())
            if calibration_speed not in (3., 4.):
                raise ValueError('Select a 3 or 4 m/s calibration.')
            laps = self.laps.get()
            if laps < 0:
                raise ValueError('Laps must be nonnegative')
            settings = validate_timeouts({key: value.get() for key, value in self.timeout_vars.items()})
            tuning = validate_tuning({key: value.get() for key, value in self.tuning_vars.items()})
            map_source = self.map_records.get(self.map_choice.get(), '')
            if action in ('plan', 'save-map') and not map_source:
                raise ValueError('Select a saved map first.')
            sys.path.insert(0, str(ROOT))
            from autodrive_roboracer.race_presets import safe_name
            track = safe_name(self.track.get())
            generated_path = ''
            if action == 'run-generated':
                selected = self.generated_records.get(self.generated_choice.get())
                if not selected:
                    raise ValueError('Select a generated path first.')
                if selected.get('track_id') != track:
                    raise ValueError('Refresh generated paths after changing the track name.')
                generated_path = Path(selected['directory']).relative_to(ROOT).as_posix()
            preset = self.records.get(self.preset.get(), '')
            if action == 'run' and not preset:
                raise ValueError('Select a saved lap first')
            if action == 'run':
                manifest = json.loads((ROOT/'saved_profiles'/preset/'manifest.json').read_text())
                if manifest['track_id'] != track:
                    raise ValueError('Refresh saved laps after changing the track name')
            settings_file = ROOT/'diagnostics/gui_settings.json'
            settings_file.parent.mkdir(parents=True, exist_ok=True)
            temporary = settings_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(settings, tuning=tuning,
                                                 generator=GENERATORS[self.generator.get()],
                                                 mapping_mode=MAPPING_MODES[self.mapping_mode.get()], calibration_speed=self.calibration_speed.get()), indent=2)+'\n', encoding='utf-8')
            temporary.replace(settings_file)
        except Exception as exc:
            self.messages.put(str(exc))
            return
        self.busy = True
        self.mapping_modes.configure(state='disabled')
        self.timeout_settings = settings
        self.best_summary.set('Waiting for planning…')
        self.path_canvas.delete('all')
        if action in ('map', 'plan'):
            self.preview_tabs.select(self.path_preview_tab)
        self.cancelled.clear()
        self.map_button.state(['disabled'])
        self.calibration_button.state(['disabled'])
        self.calibration4_button.state(['disabled'])
        self.run_button.state(['disabled'])
        self.move_button.state(['disabled'])
        self.delete_button.state(['disabled'])
        self.plan_button.state(['disabled'])
        self.save_map_button.state(['disabled'])
        self.run_generated_button.state(['disabled'])
        self.delete_generated_button.state(['disabled'])
        self.suggest_button.state(['disabled'])
        generator = GENERATORS[self.generator.get()]
        if action == 'map':
            self.messages.put('Mapping driver: '+self.mapping_mode.get())
        self.messages.put('Calibration: position on a long straight, select Autonomous, then Connect. '
                          f'One bounded {calibration_speed:g} m/s pulse followed by zero-throttle coasting; files save automatically.'
                          if action == 'calibrate' else ('Path generator: '+self.generator.get()) if action in ('map', 'plan')
                          else 'Saving selected map.' if action == 'save-map'
                          else 'Running generated path with its recorded settings; faster clean laps will be saved as verified laps.'
                          if action == 'run-generated' else 'Replaying the saved path and controller.')
        threading.Thread(target=self.worker, args=(action, track, preset, laps, generator, settings),
                         kwargs=dict(map_source=map_source, tuning=tuning, generated_path=generated_path,
                                     mapping_mode=MAPPING_MODES[self.mapping_mode.get()], calibration_speed=calibration_speed),
                         daemon=True).start()

    def stop(self):
        self.cancelled.set()
        threading.Thread(target=self.worker, args=('stop', '', '', 0), daemon=True).start()

    def close(self):
        if self.busy:
            self.stop()
            self.messages.put('Stopping; close the window again after shutdown finishes.')
        else:
            self.root.destroy()

    def poll(self):
        while not self.messages.empty():
            message = self.messages.get_nowait()
            if isinstance(message, tuple) and message[0].startswith('tuning_suggestion'):
                self.advisor_busy = False
                self.suggest_button.state(['!disabled'] if not self.busy else ['disabled'])
                if message[0] == 'tuning_suggestion':
                    self.show_suggestion(message[1])
                    message = 'Suggestion ready. Report: '+message[1]['report_file']
                else:
                    message = 'Cannot suggest settings: '+message[1]
            if isinstance(message, str) and message.startswith('{'):
                try:
                    data = json.loads(message)
                    if data.get('stage') == 'best_path_progress':
                        self.show_best_path(data)
                        if data.get('estimated_lap_s') is not None:
                            message = (f"Best validated path: estimated {data['estimated_lap_s']:.3f} s | "
                                       f"{data['length_m']:.2f} m | clearance {data['clearance_m']:.3f} m | "
                                       f"{data['elapsed_s']:.0f} s elapsed | {data['search_stage']}")
                        else:
                            message = 'Planning: validating initial path; no validated candidate yet.'
                except (ValueError, KeyError, TypeError, OSError):
                    pass
            if message is None:
                self.busy = False
                self.mapping_modes.configure(state='readonly')
                self.map_button.state(['!disabled'])
                self.calibration_button.state(['!disabled'])
                self.calibration4_button.state(['!disabled'])
                self.run_button.state(['!disabled'])
                self.refresh()
                message = 'Run finished. Saved-lap list refreshed.'
            self.text.configure(state='normal')
            self.text.insert('end', message+'\n')
            self.text.see('end')
            self.text.configure(state='disabled')
        self.root.after(100, self.poll)

    def show_best_path(self, data):
        from pathlib import PurePosixPath
        if data.get('estimated_lap_s') is None:
            self.best_summary.set('Validating the initial path…')
            return
        path = ROOT/str(PurePosixPath(data['checkpoint']).relative_to(BASE))
        if ROOT.resolve() not in path.resolve().parents:
            return
        checkpoint = json.loads(path.read_text(encoding='utf-8'))
        points = checkpoint['xy']
        self.best_summary.set(f"Estimated lap: {data['estimated_lap_s']:.3f} s\n"
                              f"Length: {data['length_m']:.2f} m\nClearance: {data['clearance_m']:.3f} m")
        w, h = max(240, self.path_canvas.winfo_width()), max(160, self.path_canvas.winfo_height())
        xs, ys = zip(*points)
        scale = min((w-24)/max(max(xs)-min(xs), .01), (h-24)/max(max(ys)-min(ys), .01))
        cx, cy = .5*(max(xs)+min(xs)), .5*(max(ys)+min(ys))
        closed = points+[points[0]]
        coordinates = [value for x, y in closed for value in (w/2+(x-cx)*scale, h/2-(y-cy)*scale)]
        self.path_canvas.delete('all')
        self.path_canvas.create_line(*coordinates, fill='#1768ad', width=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli', choices=['map', 'run', 'run-generated', 'plan', 'save-map', 'calibrate', 'stop', 'status', 'list'])
    parser.add_argument('--calibration-speed', type=float, choices=(3., 4.), default=3.)
    parser.add_argument('--generated-path', default='')
    parser.add_argument('--map-source', default='')
    parser.add_argument('--tuning-json', default='{}')
    parser.add_argument('--track', default='track_2')
    parser.add_argument('--preset', default='13p26s_20261027')
    parser.add_argument('--laps', type=int, default=3)
    for key, value in TIMEOUT_DEFAULTS.items():
        parser.add_argument('--'+key.replace('_', '-'), type=float, default=value)
    parser.add_argument('--mapping-mode', choices=list(MAPPING_MODES.values()), default='wall_follow')
    parser.add_argument('--generator', choices=list(GENERATORS.values()), default='original')
    args = parser.parse_args()
    if args.cli:
        if args.cli == 'list':
            for file in sorted((ROOT/'saved_profiles').glob('*/manifest.json')):
                row = json.loads(file.read_text())
                print(f"{file.parent.name}: {row.get('track_id')} {row['best_unity_lap_s']:.4f} s")
        else:
            execute(args.cli, args.track, args.preset, args.laps, generator=args.generator,
                    timeouts={key: getattr(args, key) for key in TIMEOUT_DEFAULTS},
                    map_source=args.map_source, tuning=json.loads(args.tuning_json),
                    generated_path=args.generated_path, mapping_mode=args.mapping_mode,
                    calibration_speed=args.calibration_speed)
        return
    import tkinter as tk
    root = tk.Tk()
    RacingWindow(root)
    root.mainloop()


if __name__ == '__main__':
    main()

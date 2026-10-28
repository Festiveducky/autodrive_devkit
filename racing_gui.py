#!/usr/bin/env python3
"""Simple host launcher: python racing_gui.py (or --cli list/map/run/stop)."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import urllib.request


ROOT = Path(__file__).resolve().parent
CONTAINER = 'roboracer-feature1-live'
BASE = '/home/autodrive_devkit/src/autodrive_devkit'
WRAPPER = BASE+'/scripts/racing_control.sh'
ARCHIVE_SHA = '1a69a6db1473e4c2cabe34e3fd38186fcde3f5bacf00e5e9fcfa0b6b43263303'
GENERATORS = {'Original (minimum curvature + lap time)': 'original',
              'Straight-line sprint': 'straight_sprint'}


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
            cancelled=None, generator='original'):
    if generator not in GENERATORS.values():
        raise ValueError('Unknown path generator')
    if action in ('map', 'run'):
        prepare(action == 'map', log)
        if cancelled is not None and cancelled.is_set():
            log('Start cancelled during setup; no driving stack was launched.')
            return
    args = docker('exec', '-i', CONTAINER, 'bash', WRAPPER, action)
    if action in ('map', 'run'):
        args += ['--track', track, '--preset', preset, '--laps', str(laps)]
        args += ['--generator', generator]
    run(args, log)


class RacingWindow:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk
        self.root = root
        root.title('RoboRacer')
        self.messages = queue.Queue()
        self.busy = False
        self.cancelled = threading.Event()
        self.track = tk.StringVar(value='track_2')
        self.preset = tk.StringVar()
        self.laps = tk.IntVar(value=3)
        self.generator = tk.StringVar(value=next(iter(GENERATORS)))
        frame = ttk.Frame(root, padding=12)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Track name (use a new name when switching tracks)').grid(
            row=0, column=0, columnspan=3, sticky='w')
        self.tracks = ttk.Combobox(frame, textvariable=self.track)
        self.tracks.grid(row=1, column=0, columnspan=3, sticky='ew', pady=4)
        ttk.Label(frame, text='Saved lap').grid(row=2, column=0, sticky='w')
        self.presets = ttk.Combobox(frame, textvariable=self.preset, state='readonly', width=62)
        self.presets.grid(row=3, column=0, columnspan=3, sticky='ew', pady=4)
        ttk.Label(frame, text='Laps (0 = continuous)').grid(row=4, column=0, sticky='w')
        ttk.Spinbox(frame, from_=0, to=100, textvariable=self.laps, width=6).grid(row=4, column=1)
        self.map_button = ttk.Button(frame, text='Map and race', command=lambda: self.start('map'))
        self.map_button.grid(row=5, column=0, pady=10, sticky='ew')
        self.run_button = ttk.Button(frame, text='Run saved', command=lambda: self.start('run'))
        self.run_button.grid(row=5, column=1, pady=10, sticky='ew')
        ttk.Button(frame, text='Stop', command=self.stop).grid(row=5, column=2, sticky='ew')
        ttk.Button(frame, text='Refresh saved laps', command=self.refresh).grid(row=6, column=0)
        ttk.Label(frame, text='Mapping path generator').grid(row=7, column=0, sticky='w')
        self.generators = ttk.Combobox(frame, textvariable=self.generator, state='readonly',
                                      values=list(GENERATORS), width=43)
        self.generators.grid(row=7, column=1, columnspan=2, sticky='ew')
        ttk.Label(frame, text='Reset Unity → Autonomous → Connect when the bridge starts.\n'
                  'Run saved uses its archived path and controller.\n'
                  'Map and race saves faster clean bests automatically after stopping.').grid(
                      row=8, column=0, columnspan=3, sticky='w', pady=8)
        self.text = tk.Text(frame, width=88, height=18, state='disabled')
        self.text.grid(row=9, column=0, columnspan=3, sticky='nsew')
        frame.rowconfigure(9, weight=1)
        for column in range(3):
            frame.columnconfigure(column, weight=1)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.tracks.bind('<<ComboboxSelected>>', lambda e: self.refresh())
        self.refresh()
        self.poll()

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
        self.tracks['values'] = sorted(tracks)
        labels = sorted(self.records, key=lambda key: float(key.split()[0]))
        self.presets['values'] = labels
        if self.preset.get() not in labels:
            self.preset.set(labels[0] if labels else '')

    def worker(self, action, track, preset, laps, generator='original'):
        try:
            execute(action, track, preset, laps, self.messages.put, self.cancelled, generator)
        except Exception as exc:
            self.messages.put('ERROR: '+str(exc))
        finally:
            if action in ('map', 'run'):
                self.messages.put(None)

    def start(self, action):
        if self.busy:
            return
        try:
            laps = self.laps.get()
            if laps < 0:
                raise ValueError('Laps must be nonnegative')
            sys.path.insert(0, str(ROOT))
            from autodrive_roboracer.race_presets import safe_name
            track = safe_name(self.track.get())
            preset = self.records.get(self.preset.get(), '')
            if action == 'run' and not preset:
                raise ValueError('Select a saved lap first')
            if action == 'run':
                manifest = json.loads((ROOT/'saved_profiles'/preset/'manifest.json').read_text())
                if manifest['track_id'] != track:
                    raise ValueError('Refresh saved laps after changing the track name')
        except Exception as exc:
            self.messages.put(str(exc))
            return
        self.busy = True
        self.cancelled.clear()
        self.map_button.state(['disabled'])
        self.run_button.state(['disabled'])
        generator = GENERATORS[self.generator.get()]
        self.messages.put('Mapping generator: '+self.generator.get() if action == 'map'
                          else 'Replaying the saved path and controller.')
        threading.Thread(target=self.worker, args=(action, track, preset, laps, generator),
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
            if message is None:
                self.busy = False
                self.map_button.state(['!disabled'])
                self.run_button.state(['!disabled'])
                self.refresh()
                message = 'Run finished. Saved-lap list refreshed.'
            self.text.configure(state='normal')
            self.text.insert('end', message+'\n')
            self.text.see('end')
            self.text.configure(state='disabled')
        self.root.after(100, self.poll)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli', choices=['map', 'run', 'stop', 'status', 'list'])
    parser.add_argument('--track', default='track_2')
    parser.add_argument('--preset', default='13p26s_20261027')
    parser.add_argument('--laps', type=int, default=3)
    parser.add_argument('--generator', choices=list(GENERATORS.values()), default='original')
    args = parser.parse_args()
    if args.cli:
        if args.cli == 'list':
            for file in sorted((ROOT/'saved_profiles').glob('*/manifest.json')):
                row = json.loads(file.read_text())
                print(f"{file.parent.name}: {row.get('track_id')} {row['best_unity_lap_s']:.4f} s")
        else:
            execute(args.cli, args.track, args.preset, args.laps, generator=args.generator)
        return
    import tkinter as tk
    root = tk.Tk()
    RacingWindow(root)
    root.mainloop()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Replay recorded data through the detector on the PC.

    python3 tools/analyze.py                 # every file in data/
    python3 tools/analyze.py data/walk*.csv  # selected files
    python3 tools/analyze.py --trace FILE    # also print the features of every window

It compiles tools/replay.cpp together with lib/synapsense_core (the very code
that runs on the board), so after changing a threshold in detector_config.h
you can see at once how every recording would have been classified.
"""
import pathlib
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
CORE = ROOT / 'lib' / 'synapsense_core'
BUILD = ROOT / '.pio' / 'replay'


def build():
    compiler = shutil.which('clang++') or shutil.which('g++')
    if compiler is None:
        sys.exit('No C++ compiler found (need clang++ or g++).')
    BUILD.parent.mkdir(exist_ok=True)
    sources = [ROOT / 'tools' / 'replay.cpp'] + sorted(CORE.glob('*.cpp'))
    inputs = sources + sorted(CORE.glob('*.h'))
    if BUILD.exists() and BUILD.stat().st_mtime > max(p.stat().st_mtime for p in inputs):
        return
    subprocess.run([compiler, '-std=c++14', '-O2', '-Wall', f'-I{CORE}', *map(str, sources), '-o', str(BUILD)],
                   check=True)


def main():
    args = sys.argv[1:]
    files = [a for a in args if a != '--trace']
    if not files:
        files = sorted(str(p) for p in (ROOT / 'data').glob('*.csv'))
    if not files:
        sys.exit('No recordings yet. Make some with tools/record.py first.')
    build()
    flags = ['--trace'] if '--trace' in args else []
    sys.exit(subprocess.run([str(BUILD), *flags, *files]).returncode)


if __name__ == '__main__':
    main()

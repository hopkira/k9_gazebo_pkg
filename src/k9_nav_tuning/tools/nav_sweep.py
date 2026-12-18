#!/usr/bin/env python3
"""Run a matrix of K9 Nav2 parameter overlays over generated doorway scenarios.

Each combination runs in its own nav_eval.py process with an isolated
Gazebo partition and ROS domain (19), so a failed run is recorded in its own
directory with logs, overlay and result.json.

Example:
  python3 nav_sweep.py --spec config/sweep_doorway.yaml --out runs/doorway
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_overlay import build_overlay_from_mapping, load_yaml  # noqa: E402

AXIS_KEYS = (
    'door_width', 'door_offset', 'approach_angle_deg', 'door_x',
    'corridor_width', 'corridor_start_x', 'corridor_end_margin',
    'door_thickness', 'corridor_thickness', 'wall_height', 'wall_half_span',
    'goal_depth', 'goal_x', 'goal_y', 'goal_yaw_deg',
)
AXIS_SHORT = {
    'door_width': 'w',
    'door_offset': 'off',
    'approach_angle_deg': 'ang',
    'door_x': 'dx',
    'corridor_width': 'cw',
    'goal_depth': 'gd',
}
SCENARIO_FLAGS = {key: '--' + key.replace('_', '-') for key in AXIS_KEYS}


def default_spec_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return (Path(get_package_share_directory('k9_nav_tuning'))
                / 'config' / 'sweep_doorway.yaml')
    except Exception:
        return Path(__file__).resolve().parent.parent / 'config' / 'sweep_doorway.yaml'


def _as_axis(value):
    return list(value) if isinstance(value, (list, tuple)) else [value]


def _label(key, value):
    short = AXIS_SHORT.get(key, key)
    if isinstance(value, float):
        text = f'{value:g}'
    else:
        text = str(value)
    text = re.sub(r'[^A-Za-z0-9_.-]+', '_', text)
    return f'{short}{text}'


def _sanitize(name):
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', str(name)).strip('_')


def _read_result(run_dir):
    path = run_dir / 'result.json'
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return None


def _row(config, axes, run_dir, result):
    result = result or {}
    scenario = result.get('scenario', {})
    row = {
        'config': config,
        'success': bool(result.get('success', False)),
        'outcome': result.get('outcome', 'missing_result'),
        'elapsed_sim_s': result.get('elapsed_sim_s'),
        'goal_error_m': result.get('goal_error_m'),
        'min_clearance_m': result.get('min_clearance_m'),
        'min_clearance_box': result.get('min_clearance_box'),
        'collision': bool(result.get('collision', False)),
        'plan_min_clearance_m': result.get('plan_min_clearance_m'),
        'goal_status': result.get('goal_status'),
        'detail': result.get('detail', ''),
        'result_dir': str(run_dir),
    }
    for key in AXIS_KEYS:
        if key in axes:
            row[key] = axes[key]
        elif key in scenario:
            row[key] = scenario[key]
    return row


def _csv_row(row):
    out = dict(row)
    out['success'] = 'true' if row['success'] else 'false'
    out['collision'] = 'true' if row['collision'] else 'false'
    for key in AXIS_KEYS:
        out.setdefault(key, '')
    return out


def _fmt(value, digits=3):
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return '-'
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def write_summaries(outdir: Path, rows):
    outdir.mkdir(parents=True, exist_ok=True)
    fields = [
        'config', 'success', 'outcome', 'elapsed_sim_s', 'goal_error_m',
        'min_clearance_m', 'min_clearance_box', 'collision',
        'plan_min_clearance_m', 'goal_status', 'detail', 'result_dir',
        *AXIS_KEYS,
    ]
    with (outdir / 'summary.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow(_csv_row(row))
    (outdir / 'summary.json').write_text(
        json.dumps(rows, indent=2, sort_keys=True) + '\n'
    )

    by_config = {}
    for row in rows:
        by_config.setdefault(row['config'], []).append(row)

    lines = ['# K9 doorway tuning summary', '']
    lines.append(f'Runs: {len(rows)}')
    lines.append('')
    lines.append('## By configuration')
    lines.append('')
    lines.append('| Config | Runs | Success | Avg sim s | Worst clearance m |')
    lines.append('| --- | ---: | ---: | ---: | ---: |')
    for config, items in by_config.items():
        n = len(items)
        ok = sum(1 for item in items if item['success'])
        times = [item['elapsed_sim_s'] for item in items
                 if isinstance(item['elapsed_sim_s'], (int, float))]
        avg_time = sum(times) / len(times) if times else None
        clearances = [item['min_clearance_m'] for item in items
                      if isinstance(item['min_clearance_m'], (int, float))]
        worst = min(clearances) if clearances else None
        lines.append(
            f'| {config} | {n} | {ok}/{n} | {_fmt(avg_time, 1)} | '
            f'{_fmt(worst, 3)} |'
        )
    lines.append('')
    lines.append('## Runs')
    lines.append('')
    lines.append('| Config | Width | Offset | Angle | Success | Outcome | '
                 'Sim s | Goal err m | Clearance m | Collision |')
    lines.append('| --- | ---: | ---: | ---: | --- | --- | ---: | ---: | ---: | --- |')
    for row in rows:
        lines.append(
            f"| {row['config']} | {_fmt(row.get('door_width'))} | "
            f"{_fmt(row.get('door_offset'))} | "
            f"{_fmt(row.get('approach_angle_deg'))} | "
            f"{_fmt(row['success'])} | {row['outcome']} | "
            f"{_fmt(row['elapsed_sim_s'], 1)} | "
            f"{_fmt(row['goal_error_m'])} | "
            f"{_fmt(row['min_clearance_m'])} | "
            f"{_fmt(row['collision'])} |"
        )
    lines.append('')
    (outdir / 'summary.md').write_text('\n'.join(lines))
    return '\n'.join(lines)


def build_runs(spec, spec_dir):
    scenario = spec.get('scenario', {}) or {}
    axis_values = {key: _as_axis(value) for key, value in scenario.items()}
    axes_names = [key for key in AXIS_KEYS if key in axis_values]
    # Preserve any unknown scenario keys as an error rather than silently ignore.
    unknown = set(axis_values) - set(AXIS_KEYS)
    if unknown:
        raise ValueError(f'unknown scenario keys in spec: {sorted(unknown)}')
    if not axes_names:
        axes_names = ['door_width']
        axis_values['door_width'] = [0.80]
    axes_names = [key for key in axes_names if isinstance(scenario.get(key), list)]
    if not axes_names:
        axes_names = ['door_width']
        axis_values['door_width'] = [axis_values.get('door_width', [0.80])[0]]

    base_overlay_path = spec.get('base_overlay')
    base_overlay = None
    if base_overlay_path:
        path = Path(base_overlay_path)
        if not path.is_absolute():
            path = spec_dir / path
        base_overlay = load_yaml(path)

    tunings = spec.get('tuning') or [{'name': 'baseline', 'overrides': {}}]
    runs = []
    for tuning in tunings:
        name = _sanitize(tuning.get('name', 'config'))
        overlay = build_overlay_from_mapping(
            tuning.get('overrides') or {}, base=base_overlay)
        for combo_values in itertools.product(
                *(axis_values[key] for key in axes_names)):
            axes = dict(zip(axes_names, combo_values))
            static = {key: value for key, value in scenario.items()
                      if key not in axes_names}
            run_axes = {**static, **axes}
            suffix = '_'.join(_label(key, axes[key]) for key in axes_names)
            run_name = name if not suffix else f'{name}__{suffix}'
            runs.append({
                'name': run_name,
                'tuning': name,
                'axes': run_axes,
                'overlay': overlay,
            })
    return runs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spec', default=None,
                        help='Sweep spec YAML (default: package config)')
    parser.add_argument('--out', default='runs/doorway',
                        help='Output directory for per-run folders and summaries')
    parser.add_argument('--force', action='store_true',
                        help='Re-run combinations whose result.json already exists')
    parser.add_argument('--max-runs', type=int, default=None,
                        help='Maximum number of evaluations to launch')
    parser.add_argument('--dry-run', action='store_true',
                        help='Print planned runs and exit')
    parser.add_argument('--require-success', action='store_true',
                        help='Exit nonzero if no run succeeds')
    args = parser.parse_args(argv)

    spec_path = Path(args.spec) if args.spec else default_spec_file()
    spec = load_yaml(spec_path)
    spec_dir = spec_path.resolve().parent
    outdir = Path(args.out).resolve()
    outdir.mkdir(parents=True, exist_ok=True)

    runs = build_runs(spec, spec_dir)
    (outdir / 'spec.yaml').write_text(yaml.safe_dump(spec, sort_keys=False))
    options = spec.get('options') or {}
    eval_script = Path(__file__).with_name('nav_eval.py')
    if not eval_script.is_file():
        eval_script = spec_dir / 'nav_eval.py'
    if not eval_script.is_file():
        raise RuntimeError(f'nav_eval.py not found next to {__file__}')

    rows = []
    executed = 0
    for run in runs:
        run_dir = outdir / run['name']
        run_dir.mkdir(parents=True, exist_ok=True)
        existing = None if args.force else _read_result(run_dir)
        if existing is not None:
            rows.append(_row(run['tuning'], run['axes'], run_dir, existing))
            print(f"[skip] {run['name']}: {existing.get('outcome')}", flush=True)
            continue

        overlay_path = run_dir / 'input_overlay.yaml'
        overlay_path.write_text(yaml.safe_dump(run['overlay'], sort_keys=False))

        cmd = [
            sys.executable, str(eval_script),
            '--outdir', str(run_dir),
            '--overlay', str(overlay_path),
        ]
        for key, value in run['axes'].items():
            if value is not None and key in SCENARIO_FLAGS:
                cmd += [SCENARIO_FLAGS[key], str(value)]
        for key in ('sim_ready_timeout', 'nav_ready_timeout',
                    'sim_timeout', 'wall_timeout'):
            if key in options:
                cmd += ['--' + key.replace('_', '-'), str(options[key])]

        if args.dry_run:
            print(' '.join(cmd), flush=True)
            continue

        if args.max_runs is not None and executed >= args.max_runs:
            print(f'[stop] reached --max-runs={args.max_runs}', flush=True)
            break

        print(f"[run ] {run['name']}", flush=True)
        call_log = run_dir / 'call.log'
        t0 = time.monotonic()
        with call_log.open('w') as log:
            proc = subprocess.run(
                cmd, stdout=log, stderr=subprocess.STDOUT, text=True
            )
        elapsed = time.monotonic() - t0
        executed += 1
        result = _read_result(run_dir)
        if result is None:
            print(
                f"[fail] {run['name']}: harness exit {proc.returncode} "
                f'({elapsed:.1f}s); see {call_log}',
                flush=True,
            )
            result = {
                'outcome': 'harness_error',
                'success': False,
                'scenario': run['axes'],
                'detail': f'nav_eval exit {proc.returncode}',
            }
        else:
            print(
                f"[done] {run['name']}: {result.get('outcome')} "
                f"(success={result.get('success')}, "
                f"sim={result.get('elapsed_sim_s')}s, "
                f"clearance={result.get('min_clearance_m')}m, "
                f"wall={elapsed:.1f}s)",
                flush=True,
            )
        rows.append(_row(run['tuning'], run['axes'], run_dir, result))

    if args.dry_run:
        return 0

    summary = write_summaries(outdir, rows)
    print()
    print(summary, flush=True)
    print(f'Saved summaries under {outdir}', flush=True)
    if args.require_success and not any(row['success'] for row in rows):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Summarise one V2.1 evidence run into timing_summary.json.

Usage (on the board or on a copy of the run directory)::

    python3 scripts/analyze-tf-evidence.py ~/s100_data/diagnostics/tf-v21/<run_id>

Reads ``controller.jsonl`` (channel A), ``observer.jsonl`` (channel B) and the
manifests, and writes ``timing_summary.json`` next to them.  Percentiles are
computed per phase, never pooled across phases, because a parking stop and a
drive have different budgets.
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys


def read_jsonl(path):
    rows = []
    if not path.exists():
        return rows
    with path.open(encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def percentile(values, point):
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(round(point * (len(ordered) - 1)))))
    return round(ordered[index], 4)


def stats(values, digits=4):
    values = [value for value in values if isinstance(value, (int, float))]
    if not values:
        return None
    return {
        'count': len(values),
        'p50': percentile(values, 0.50),
        'p95': percentile(values, 0.95),
        'p99': percentile(values, 0.99),
        'max': round(max(values), digits),
        'mean': round(sum(values) / len(values), digits),
    }


def analyze(directory):
    controller = read_jsonl(directory / 'controller.jsonl')
    observer = read_jsonl(directory / 'observer.jsonl')
    manifest = {}
    path = directory / 'manifest.json'
    if path.exists():
        manifest = json.loads(path.read_text(encoding='utf-8'))

    by_kind = defaultdict(list)
    for row in controller:
        by_kind[row.get('kind', '?')].append(row)

    localization = by_kind.get('localization', [])
    codes = Counter(row.get('code') for row in localization)
    ages = [row.get('age_s') for row in localization
            if isinstance(row.get('age_s'), (int, float))]
    # 1 Hz system rows also carry the verdict; use them when the controller
    # recorded no unhealthy localisation row (i.e. a healthy soak).
    system_rows = by_kind.get('system', [])
    system_codes = Counter(row.get('tf_code') for row in system_rows
                           if row.get('tf_code'))
    system_ages = [row.get('tf_age_s') for row in system_rows
                   if isinstance(row.get('tf_age_s'), (int, float))]
    if not ages:
        ages = system_ages
    if not codes:
        codes = system_codes
    lookups = [row.get('lookup_ms') for row in localization
               if isinstance(row.get('lookup_ms'), (int, float))]
    progress = [row.get('progress_silence_s') for row in localization
                if isinstance(row.get('progress_silence_s'), (int, float))]

    ticks = by_kind.get('tick', [])
    tick_cost = [row.get('cost_ms') for row in ticks
                 if isinstance(row.get('cost_ms'), (int, float))]
    tick_gap = [row.get('interval_ms') for row in ticks
                if isinstance(row.get('interval_ms'), (int, float))]
    phases = Counter(row.get('state') for row in ticks)

    systems = by_kind.get('system', [])
    load = [row.get('load1') for row in systems
            if isinstance(row.get('load1'), (int, float))]
    mem = [row.get('mem_available') for row in systems
           if isinstance(row.get('mem_available'), (int, float))]
    tick_stats = None
    for row in reversed(systems):
        if isinstance(row.get('loop'), dict):
            tick_stats = row['loop']
            break

    queries = [row for row in observer if row.get('kind') == 'query']
    observer_errors = Counter(row.get('code') for row in queries
                              if not row.get('ok'))
    observer_ages = [row.get('age_s') for row in queries
                     if isinstance(row.get('age_s'), (int, float))]
    observer_lookup = [row.get('lookup_ms') for row in queries
                       if isinstance(row.get('lookup_ms'), (int, float))]

    # The probe's own final report covers every query (the JSONL only keeps
    # anomalies), so it is the authoritative aggregate for channel B.
    final_report = None
    final_path = directory / 'observer-final.json'
    if final_path.exists():
        try:
            final = json.loads(final_path.read_text(encoding='utf-8'))
        except json.JSONDecodeError:
            final = None
        if final:
            final_report = {
                'duration_s': final.get('duration_s'),
                'queries': final.get('queries'),
                'edges': final.get('edges'),
                'streams': final.get('streams'),
                'first_complete_chain_at': final.get('first_complete_chain_at'),
            }
            if final_report['queries']:
                observer_errors = Counter(final_report['queries'].get(
                    'errors') or {})

    return {
        'schema': 's100.timing_summary/1',
        'run_id': directory.name,
        'manifest': {
            'session': manifest.get('session'),
            'boot_id': manifest.get('boot_id'),
            'started_at': manifest.get('started_at'),
            'finished_at': manifest.get('finished_at'),
            'evidence_incomplete': manifest.get('evidence_incomplete'),
            'incomplete_reasons': manifest.get('incomplete_reasons'),
            'source_fingerprint': manifest.get('source_fingerprint'),
            'thresholds': manifest.get('thresholds'),
        },
        'channel_a': {
            'samples': len(controller),
            'kinds': {kind: len(rows) for kind, rows in by_kind.items()},
            'localization_codes': dict(codes),
            'combined_age_s': stats(ages),
            'progress_silence_s': stats(progress),
            'lookup_ms': stats(lookups),
            'tick_cost_ms': stats(tick_cost),
            'tick_interval_ms': stats(tick_gap),
            'phases': dict(phases),
            'loop_budget_from_system': tick_stats,
            'load1': stats(load),
            'mem_available_mb': stats(
                [value / 1048576.0 for value in mem] if mem else []),
        },
        'channel_b': {
            'samples': len(queries),
            'query_errors': dict(observer_errors),
            'combined_age_s': stats(observer_ages),
            'lookup_ms': stats(observer_lookup),
            'file': 'observer.jsonl',
            'final_report': final_report,
        },
        'notes': [
            'channel A = controller process (time.monotonic of that process)',
            'channel B = independent tf_probe (its own monotonic clock)',
            'monotonic values are only comparable on the same boot_id',
            'phase percentiles are not pooled: see channel_a.phases',
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--output', default=None)
    args = parser.parse_args(argv)
    directory = Path(args.directory).expanduser()
    if not directory.is_dir():
        raise SystemExit(f'not a directory: {directory}')
    summary = analyze(directory)
    output = Path(args.output).expanduser() if args.output else (
        directory / 'timing_summary.json')
    output.write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())

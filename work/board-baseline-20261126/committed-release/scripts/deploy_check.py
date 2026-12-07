#!/usr/bin/env python3
"""Plan 112/S6: release allow-list gate for limited deployments.

The plan allows only a small, explicitly listed set of files to change in a
"limited deployment".  This tool freezes the working tree into a baseline
manifest (``record``), then re-hashes the same roots later and refuses to
approve the release when a file *outside* the package allow-list changed
(``check``).

Only the plan-112 runtime/tooling roots are scanned, so unrelated working-tree
activity (docs, ``pc/``, ``archive/``, build output) is never blamed on -- nor
hidden by -- this gate:

* ``board/simple_follower_ros2/simple_follower_ros2``
* ``board/simple_follower_ros2/test``
* ``board/simple_follower_ros2/launch``
* ``board/simple_follower_ros2/param``
* ``board/simple_follower_ros2/parameters``
* ``board/simple_follower_ros2/msg``
* ``scripts``

The baseline is deliberately built from the working tree, not from Git HEAD, so
an uncommitted edit is recorded honestly.  ``git_head`` is stored only to flag a
stale/foreign baseline; a stale baseline by itself never fails the check.

Usage::

    python scripts/deploy_check.py record --repo . --out baseline.json
    python scripts/deploy_check.py check --repo . --package S2 \\
        --baseline baseline.json --allowlist scripts/plan112-allowlist.json
    python scripts/deploy_check.py --self-test

Exit codes: 0 = every change is allowed (or nothing changed), 1 = unauthorized
changes, 2 = usage/IO error (missing baseline, unknown package, unreadable
file, ...).

Limitations: the manifest records file hashes, not file modes, so a chmod-only
change is invisible; and a baseline stored *inside* a scanned root would itself
be hashed by later ``record`` runs (keep it outside the repository).
"""

import argparse
import contextlib
import datetime
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

SCHEMA = 's100.deploy-baseline/1'
ALLOWLIST_SCHEMA = 's100.deploy-allowlist/1'

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_ALLOWLIST = SCRIPT_DIR / 'plan112-allowlist.json'

# Only these roots participate in the gate, in this order.
SCAN_ROOTS = (
    'board/simple_follower_ros2/simple_follower_ros2',
    'board/simple_follower_ros2/test',
    'board/simple_follower_ros2/launch',
    'board/simple_follower_ros2/param',
    'board/simple_follower_ros2/parameters',
    'board/simple_follower_ros2/msg',
    'scripts',
)

CHUNK_SIZE = 1024 * 1024

# Directory names never walked (matched on the directory basename at any depth).
EXCLUDED_DIR_NAMES = frozenset({'__pycache__', '.pytest_cache', 'backups'})
EXCLUDED_DIR_PREFIXES = ('.board-sync-tmp-',)
# File names never hashed.
EXCLUDED_FILE_SUFFIXES = ('.pyc',)
EXCLUDED_FILE_MARKERS = ('.bak.',)
EXCLUDED_FILE_PREFIXES = ('.board-sync-tmp-',)

STATUS_ORDER = {'added': 0, 'modified': 1, 'deleted': 2}


class DeployCheckError(Exception):
    """A usage/IO problem: the caller must exit with code 2."""


# ---------------------------------------------------------------------------
# tree hashing
# ---------------------------------------------------------------------------

def _is_excluded_dir(name):
    return name in EXCLUDED_DIR_NAMES or name.startswith(EXCLUDED_DIR_PREFIXES)


def _is_excluded_file(name):
    return (name.endswith(EXCLUDED_FILE_SUFFIXES)
            or any(marker in name for marker in EXCLUDED_FILE_MARKERS)
            or name.startswith(EXCLUDED_FILE_PREFIXES))


def _sha256_file(path):
    """Hash one regular file with sha256 in fixed-size chunks."""
    digest = hashlib.sha256()
    try:
        with open(path, 'rb') as handle:
            while True:
                block = handle.read(CHUNK_SIZE)
                if not block:
                    break
                digest.update(block)
    except OSError as error:
        raise DeployCheckError(f'cannot hash {path}: {error}') from error
    return digest.hexdigest()


def collect_tree(repo):
    """Hash the scanned roots of *repo*.

    Returns ``(files, missing_roots, excluded_count)`` where *files* maps a
    forward-slash repository-relative path to its sha256 hex digest.
    """
    repo = Path(repo)
    files = {}
    missing_roots = []
    excluded = 0
    for rel_root in SCAN_ROOTS:
        root = repo / rel_root
        if not root.is_dir():
            missing_roots.append(rel_root)
            continue
        for dirpath, dirnames, filenames in os.walk(root):
            dirnames[:] = sorted(name for name in dirnames
                                 if not _is_excluded_dir(name))
            for name in sorted(filenames):
                if _is_excluded_file(name):
                    excluded += 1
                    continue
                full = Path(dirpath) / name
                try:
                    if full.is_symlink() or not full.is_file():
                        excluded += 1
                        continue
                    relative = full.relative_to(repo).as_posix()
                except OSError as error:
                    raise DeployCheckError(
                        f'cannot inspect {full}: {error}') from error
                files[relative] = _sha256_file(full)
    return files, missing_roots, excluded


def git_head(repo):
    """Return ``git -C repo rev-parse HEAD`` or ``None`` when unavailable."""
    try:
        completed = subprocess.run(
            ['git', '-C', str(repo), 'rev-parse', 'HEAD'],
            capture_output=True,
            text=True,
            timeout=15,
            stdin=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    head = completed.stdout.strip()
    return head or None


# ---------------------------------------------------------------------------
# manifest / allow-list IO
# ---------------------------------------------------------------------------

def _read_json(path, label):
    try:
        text = Path(path).read_text(encoding='utf-8')
    except FileNotFoundError as error:
        raise DeployCheckError(f'{label} not found: {path}') from error
    except OSError as error:
        raise DeployCheckError(f'cannot read {label} {path}: {error}') from error
    try:
        payload = json.loads(text)
    except json.JSONDecodeError as error:
        raise DeployCheckError(
            f'{label} is not valid JSON ({path}): {error}') from error
    if not isinstance(payload, dict):
        raise DeployCheckError(f'{label} must be a JSON object: {path}')
    return payload


def _normalize_rel(value):
    value = value.replace('\\', '/').strip()
    while value.startswith('./'):
        value = value[2:]
    return value


def _validate_baseline(payload, path):
    schema = payload.get('schema')
    if schema != SCHEMA:
        raise DeployCheckError(
            f'unsupported baseline schema {schema!r} in {path} '
            f'(expected {SCHEMA!r}); re-record the baseline')
    files = payload.get('files')
    if not isinstance(files, dict):
        raise DeployCheckError(f'baseline has no "files" object: {path}')
    normalized = {}
    for rel, digest in files.items():
        if not isinstance(rel, str) or not isinstance(digest, str):
            raise DeployCheckError(
                f'baseline contains a malformed entry: {rel!r}: {digest!r}')
        normalized[_normalize_rel(rel)] = digest
    return normalized


def _validate_allowlist_entry(entry):
    value = _normalize_rel(entry)
    if not value:
        raise DeployCheckError('allow-list contains an empty path')
    if (value.startswith('/') or ':' in value
            or any(part == '..' for part in value.split('/'))):
        raise DeployCheckError(
            f'allow-list path must be repository-relative: {entry!r}')
    return value


def load_allowlist(path, package):
    """Return the set of repository-relative paths allowed for *package*."""
    payload = _read_json(path, 'allowlist')
    if payload.get('schema') != ALLOWLIST_SCHEMA:
        raise DeployCheckError(
            f'unsupported allow-list schema {payload.get("schema")!r} in '
            f'{path} (expected {ALLOWLIST_SCHEMA!r})')
    packages = payload.get('packages')
    if not isinstance(packages, dict):
        raise DeployCheckError(f'allow-list has no "packages" object: {path}')
    if package not in packages:
        known = ', '.join(sorted(packages)) or '(none)'
        raise DeployCheckError(
            f'package {package!r} is not defined in {path} (known packages: '
            f'{known})')
    entries = packages[package]
    if not isinstance(entries, list):
        raise DeployCheckError(
            f'allow-list for package {package!r} must be a JSON array in {path}')
    allowed = set()
    for entry in entries:
        if not isinstance(entry, str):
            raise DeployCheckError(
                f'allow-list for package {package!r} contains a non-string '
                f'entry in {path}')
        allowed.add(_validate_allowlist_entry(entry))
    return allowed


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

def _now_iso():
    return datetime.datetime.now().astimezone().isoformat(timespec='seconds')


def _fail(message):
    print(f'deploy check: error: {message}', file=sys.stderr)
    return 2


def _under_scan_root(rel):
    rel = _normalize_rel(rel)
    return any(rel == root or rel.startswith(root + '/') for root in SCAN_ROOTS)


def _same_path(first, second):
    def normalize(path):
        try:
            return os.path.normcase(os.path.realpath(str(path)))
        except OSError:
            return os.path.normcase(os.path.abspath(str(path)))

    return normalize(first) == normalize(second)


# ---------------------------------------------------------------------------
# record
# ---------------------------------------------------------------------------

def cmd_record(args):
    repo_arg = Path(args.repo)
    try:
        if not repo_arg.is_dir():
            raise DeployCheckError(f'repo directory not found: {args.repo}')
        repo = repo_arg.resolve()
        files, missing_roots, excluded = collect_tree(repo)
        head = git_head(repo)
    except DeployCheckError as error:
        return _fail(error)

    payload = {
        'schema': SCHEMA,
        'created_at': _now_iso(),
        'git_head': head,
        'repo': str(repo),
        'files': files,
    }

    out = Path(args.out).expanduser()
    try:
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, 'w', encoding='utf-8', newline='\n') as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2,
                      sort_keys=True)
            handle.write('\n')
    except OSError as error:
        return _fail(f'cannot write manifest {out}: {error}')

    print(f'record: repo={repo}')
    print(f'record: manifest={out.resolve()}')
    print(f'record: files={len(files)} excluded={excluded} '
          f'scan_roots={len(SCAN_ROOTS) - len(missing_roots)}/{len(SCAN_ROOTS)}')
    print(f'record: git_head={head or "null"}')
    for rel_root in missing_roots:
        print(f'WARNING: scan root missing (skipped): {rel_root}')
    try:
        out_relative = out.resolve().relative_to(repo).as_posix()
    except ValueError:
        out_relative = None
    if out_relative is not None and _under_scan_root(out_relative):
        print('WARNING: baseline is inside a scanned root; later manifests '
              'will include it')
    print('record: OK')
    return 0


# ---------------------------------------------------------------------------
# check
# ---------------------------------------------------------------------------

def cmd_check(args):
    package = args.package
    repo_arg = Path(args.repo)
    baseline_path = Path(args.baseline)
    allowlist_path = Path(args.allowlist)

    try:
        if not repo_arg.is_dir():
            raise DeployCheckError(f'repo directory not found: {args.repo}')
        repo = repo_arg.resolve()
        baseline_payload = _read_json(baseline_path, 'baseline')
        baseline_files = _validate_baseline(baseline_payload, baseline_path)
        allowed = load_allowlist(allowlist_path, package)
        current_files, missing_roots, _excluded = collect_tree(repo)
        current_head = git_head(repo)
    except DeployCheckError as error:
        return _fail(error)

    baseline_head = baseline_payload.get('git_head')
    if not isinstance(baseline_head, str):
        baseline_head = None

    warnings = []
    baseline_repo = baseline_payload.get('repo')
    if isinstance(baseline_repo, str) and baseline_repo:
        if not _same_path(Path(baseline_repo), repo):
            warnings.append(
                f'foreign baseline: recorded repo {baseline_repo!r} does not '
                f'match current repo {str(repo)!r}')
    else:
        warnings.append('baseline does not record its repo; it cannot be '
                        'proven to belong to this working tree')
    if baseline_head is None:
        warnings.append('baseline has no git_head (recorded without Git); '
                        'freshness cannot be proven')
    elif current_head is None:
        warnings.append(f'current git_head unavailable (baseline git_head '
                        f'{baseline_head}); freshness cannot be proven')
    elif baseline_head != current_head:
        warnings.append(f'stale baseline: recorded git_head {baseline_head} != '
                        f'current git_head {current_head}')
    for rel_root in missing_roots:
        warnings.append(f'scan root missing now; its baseline files count as '
                        f'deleted: {rel_root}')
    outside_roots = sorted(rel for rel in baseline_files
                           if not _under_scan_root(rel))
    if outside_roots:
        warnings.append(
            f'baseline lists {len(outside_roots)} path(s) outside the scanned '
            f'roots; they are treated as deleted')

    changed = []
    for rel in sorted(set(baseline_files) | set(current_files)):
        before = baseline_files.get(rel)
        after = current_files.get(rel)
        if before is None:
            status = 'added'
        elif after is None:
            status = 'deleted'
        elif before != after:
            status = 'modified'
        else:
            continue
        changed.append({
            'path': rel,
            'status': status,
            'allowed': rel in allowed,
        })
    changed.sort(key=lambda item: (STATUS_ORDER[item['status']], item['path']))
    unauthorized = [item for item in changed if not item['allowed']]

    print(f'deploy check: package={package}')
    print(f'deploy check: repo={repo}')
    print(f'deploy check: baseline={baseline_path.resolve()} '
          f'(schema={baseline_payload.get("schema")}, '
          f'created_at={baseline_payload.get("created_at")}, '
          f'git_head={baseline_head or "null"}, '
          f'files={len(baseline_files)})')
    print(f'deploy check: allowlist={allowlist_path.resolve()} '
          f'(allowed_paths={len(allowed)})')
    print(f'deploy check: current_git_head={current_head or "null"}')
    for warning in warnings:
        print(f'WARNING: {warning}')
    print(f'deploy check: scanned={len(current_files)} '
          f'baseline={len(baseline_files)} changed={len(changed)}')
    if changed:
        print('changed files:')
        for item in changed:
            marker = 'allowed' if item['allowed'] else 'UNAUTHORIZED'
            print(f'  {item["status"]:<9} {item["path"]}  [{marker}]')
    else:
        print('changed files: none')
    if unauthorized:
        print(f'unauthorized changes ({len(unauthorized)}):')
        for item in unauthorized:
            print(f'  {item["status"]:<9} {item["path"]}')
        print(f'RESULT: FAIL - {len(unauthorized)} unauthorized change(s) '
              f'for package {package}')
        return 1
    if changed:
        print(f'RESULT: PASS - all {len(changed)} change(s) are listed in '
              f'package {package}')
    else:
        print(f'RESULT: PASS - working tree matches baseline for package '
              f'{package}')
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def build_parser():
    parser = argparse.ArgumentParser(
        prog='deploy_check.py',
        description='Plan 112/S6 release allow-list gate: hash the plan-112 '
                    'roots, compare against a frozen baseline, and fail when a '
                    'file outside the package allow-list changed.',
        epilog='exit codes: 0 all changes allowed, 1 unauthorized changes, '
               '2 usage/IO error',
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        '--self-test', action='store_true',
        help='run the built-in fixture self-test and exit '
             '(SELF-TEST PASS / FAIL)')
    subparsers = parser.add_subparsers(dest='command', metavar='{record,check}')

    record = subparsers.add_parser(
        'record', help='freeze a baseline manifest of the scanned tree')
    record.add_argument('--repo', required=True,
                        help='repository root to scan')
    record.add_argument('--out', required=True,
                        help='baseline manifest JSON to write')

    check = subparsers.add_parser(
        'check', help='compare the tree to a baseline using a package '
                      'allow-list')
    check.add_argument('--repo', required=True,
                       help='repository root to scan')
    check.add_argument('--package', required=True,
                       help='package id defined in the allow-list (e.g. S2)')
    check.add_argument('--baseline', required=True,
                       help='baseline manifest JSON written by record')
    check.add_argument('--allowlist', default=str(DEFAULT_ALLOWLIST),
                       help='allow-list JSON (default: %(default)s)')
    return parser


def run(argv):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        if args.command is not None:
            parser.error('--self-test cannot be combined with a subcommand')
        return self_test()
    if args.command == 'record':
        return cmd_record(args)
    if args.command == 'check':
        return cmd_check(args)
    parser.print_help()
    return 2


def main(argv=None):
    return run(argv)


# ---------------------------------------------------------------------------
# self-test
# ---------------------------------------------------------------------------

def _invoke_cli(argv):
    """Run the CLI in-process, capturing output and SystemExit/exit codes."""
    stdout = io.StringIO()
    stderr = io.StringIO()
    code = 2
    try:
        with contextlib.redirect_stdout(stdout), \
                contextlib.redirect_stderr(stderr):
            code = run(argv)
    except SystemExit as exit_signal:
        code = exit_signal.code if isinstance(exit_signal.code, int) else 2
    return code, stdout.getvalue(), stderr.getvalue()


def _self_test_body(base, results):
    repo = base / 'repo'

    def write(rel, text='fixture\n'):
        path = repo / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding='utf-8', newline='\n')

    def append(rel, text):
        path = repo / rel
        with open(path, 'a', encoding='utf-8', newline='\n') as handle:
            handle.write(text)

    def expect(name, outcome, want_code, contains=(), absent=()):
        code, stdout, stderr = outcome
        combined = stdout + stderr
        problems = []
        if code != want_code:
            problems.append(f'exit code {code}, expected {want_code}')
        for needle in contains:
            if needle not in combined:
                problems.append(f'output missing {needle!r}')
        for needle in absent:
            if needle in combined:
                problems.append(f'output unexpectedly contains {needle!r}')
        results.append((name, not problems, '; '.join(problems)))

    # Fixture repository: every scanned root, plus files that must be ignored.
    write('scripts/keep.py')
    write('scripts/other.py')
    write('scripts/allowed.py')
    write('scripts/fixture.bak.20260101')
    write('scripts/junk.pyc')
    write('scripts/.board-sync-tmp-file')
    write('scripts/__pycache__/junk.cpython-312.pyc')
    write('scripts/.pytest_cache/state.json')
    write('scripts/backups/keep.py')
    write('scripts/.board-sync-tmp-abc/file.txt')
    write('board/simple_follower_ros2/simple_follower_ros2/main.py')
    write('board/simple_follower_ros2/test/test_fixture.py')
    write('board/simple_follower_ros2/launch/fixture.launch.py')
    write('board/simple_follower_ros2/param/fixture.yaml')
    write('board/simple_follower_ros2/parameters/fixture.yaml')
    write('board/simple_follower_ros2/msg/Fixture.msg')

    # Optional fixture Git repo makes the git_head field deterministic.
    if shutil.which('git'):
        subprocess.run(['git', 'init', '-q', str(repo)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(['git', '-C', str(repo), 'add', '-A'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(
            ['git', '-C', str(repo), '-c', 'user.name=fixture',
             '-c', 'user.email=fixture@example.invalid',
             'commit', '-qm', 'fixture'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    fixture_head = git_head(repo)

    baseline_path = base / 'baseline.json'
    allowlist_path = base / 'allowlist.json'
    allowlist_path.write_text(json.dumps({
        'schema': ALLOWLIST_SCHEMA,
        'packages': {'P': ['scripts/allowed.py']},
    }, indent=2, sort_keys=True) + '\n', encoding='utf-8')

    def record():
        return _invoke_cli(['record', '--repo', str(repo),
                            '--out', str(baseline_path)])

    def check(package='P', baseline=None, allowlist=None):
        return _invoke_cli([
            'check',
            '--repo', str(repo),
            '--package', package,
            '--baseline', str(baseline if baseline is not None
                              else baseline_path),
            '--allowlist', str(allowlist if allowlist is not None
                               else allowlist_path),
        ])

    # 1. record/check round-trip on an unchanged tree.
    expect('record writes a manifest and exits 0', record(), 0,
           contains=['record: OK'])
    expect('unchanged tree passes', check(), 0,
           contains=['RESULT: PASS', 'package=P', 'changed files: none'])

    # 2. manifest shape + exclusions.
    manifest = json.loads(baseline_path.read_text(encoding='utf-8'))

    def manifest_is_clean():
        problems = []
        if manifest.get('schema') != SCHEMA:
            problems.append(f'schema is {manifest.get("schema")!r}')
        if 'created_at' not in manifest:
            problems.append('created_at missing')
        if 'git_head' not in manifest:
            problems.append('git_head missing')
        if not isinstance(manifest.get('repo'), str):
            problems.append('repo missing')
        files = manifest.get('files')
        if not isinstance(files, dict):
            return False, 'files is not an object'
        expected = (
            'scripts/keep.py',
            'scripts/other.py',
            'scripts/allowed.py',
            'board/simple_follower_ros2/simple_follower_ros2/main.py',
            'board/simple_follower_ros2/test/test_fixture.py',
            'board/simple_follower_ros2/launch/fixture.launch.py',
            'board/simple_follower_ros2/param/fixture.yaml',
            'board/simple_follower_ros2/parameters/fixture.yaml',
            'board/simple_follower_ros2/msg/Fixture.msg',
        )
        for rel in expected:
            if rel not in files:
                problems.append(f'missing {rel}')
        for rel in files:
            parts = rel.split('/')
            if ('\\' in rel or '__pycache__' in parts
                    or '.pytest_cache' in parts or 'backups' in parts
                    or rel.endswith('.pyc') or '.bak.' in rel
                    or parts[-1].startswith('.board-sync-tmp-')):
                problems.append(f'excluded path leaked: {rel}')
        return not problems, '; '.join(problems)

    result, detail = manifest_is_clean()
    results.append(('manifest shape, sorted keys and exclusions',
                    result, detail))

    # 3. An allowed modification passes.
    append('scripts/allowed.py', '# allowed change\n')
    expect('allowed modification passes', check(), 0,
           contains=['modified', 'scripts/allowed.py', '[allowed]',
                     'RESULT: PASS'])
    expect('re-record after allowed modification succeeds', record(), 0)

    # 4. An unauthorized modification fails.
    append('scripts/other.py', '# unauthorized change\n')
    expect('unauthorized modification fails', check(), 1,
           contains=['UNAUTHORIZED', 'scripts/other.py', 'RESULT: FAIL'])
    expect('re-record after unauthorized modification succeeds', record(), 0)

    # 5. An unauthorized added file fails.
    write('scripts/added.py', '# added\n')
    expect('unauthorized added file fails', check(), 1,
           contains=['added', 'scripts/added.py', 'UNAUTHORIZED'])
    (repo / 'scripts/added.py').unlink()
    expect('re-record after removing added file succeeds', record(), 0)

    # 6. An unauthorized deletion fails.
    (repo / 'scripts/other.py').unlink()
    expect('unauthorized deletion fails', check(), 1,
           contains=['deleted', 'scripts/other.py', 'UNAUTHORIZED'])
    write('scripts/other.py', '# restored\n')
    expect('re-record after restoring deleted file succeeds', record(), 0)

    # 7. A deleted allow-listed file is reported and passes.
    (repo / 'scripts/allowed.py').unlink()
    expect('deleted allowed file is reported and passes', check(), 0,
           contains=['deleted', 'scripts/allowed.py', '[allowed]',
                     'RESULT: PASS'])
    expect('re-record after allowed deletion succeeds', record(), 0)

    # 8. Excluded paths never count as changes.
    write('scripts/__pycache__/new.cpython-312.pyc')
    write('scripts/backups/other.py')
    write('scripts/new.bak.20260101')
    write('scripts/.board-sync-tmp-new/file.txt')
    expect('excluded paths do not count as changes', check(), 0,
           contains=['changed files: none', 'RESULT: PASS'])

    # 9. Usage/IO errors exit 2.
    expect('missing baseline exits 2',
           check(baseline=base / 'does-not-exist.json'), 2,
           contains=['not found'])
    expect('unknown package exits 2', check(package='NOPE'), 2,
           contains=['NOPE', 'known packages'])
    expect('missing allow-list exits 2',
           check(allowlist=base / 'no-allowlist.json'), 2,
           contains=['allowlist not found'])
    broken = base / 'broken.json'
    broken.write_text('{not json', encoding='utf-8')
    expect('malformed baseline exits 2', check(baseline=broken), 2,
           contains=['not valid JSON'])
    expect('record on missing repo exits 2',
           _invoke_cli(['record', '--repo', str(base / 'no-such-repo'),
                        '--out', str(base / 'unused.json')]), 2,
           contains=['repo directory not found'])
    expect('--self-test cannot be combined with a subcommand',
           _invoke_cli(['--self-test', 'record', '--repo', '.',
                        '--out', str(base / 'x.json')]), 2,
           contains=['--self-test cannot be combined'])

    # 10. Stale/foreign baseline warns but does not fail on an unchanged tree.
    current_baseline = json.loads(baseline_path.read_text(encoding='utf-8'))
    foreign = dict(current_baseline)
    foreign['repo'] = str(base / 'elsewhere')
    foreign_path = base / 'foreign.json'
    foreign_path.write_text(json.dumps(foreign, indent=2, sort_keys=True) + '\n',
                            encoding='utf-8')
    expect('foreign baseline warns but passes unchanged tree',
           check(baseline=foreign_path), 0,
           contains=['WARNING: foreign baseline', 'RESULT: PASS'])

    stale = dict(current_baseline)
    stale['git_head'] = 'f' * 40
    stale_path = base / 'stale.json'
    stale_path.write_text(json.dumps(stale, indent=2, sort_keys=True) + '\n',
                          encoding='utf-8')
    stale_outcome = check(baseline=stale_path)
    if fixture_head:
        expect('stale baseline warns but passes unchanged tree',
               stale_outcome, 0,
               contains=['WARNING: stale baseline', 'RESULT: PASS'])
    else:
        # No fixture Git repo: the current tree cannot prove freshness either.
        expect('baseline without a usable git_head warns but passes',
               stale_outcome, 0,
               contains=['WARNING: current git_head unavailable',
                         'RESULT: PASS'])


def self_test():
    results = []
    temp_dir = tempfile.mkdtemp(prefix='plan112-deploy-check-')
    print(f'self-test: fixtures under {temp_dir} (removed afterwards)')
    try:
        try:
            _self_test_body(Path(temp_dir), results)
        except Exception as error:  # pragma: no cover - harness safety net
            results.append(('self-test harness', False,
                            f'{type(error).__name__}: {error}'))
    finally:
        shutil.rmtree(temp_dir, ignore_errors=True)

    passed = 0
    for name, ok, detail in results:
        if ok:
            passed += 1
            print(f'[PASS] {name}')
        else:
            print(f'[FAIL] {name}' + (f' -- {detail}' if detail else ''))
    print(f'self-test: {passed}/{len(results)} case(s) passed')
    if results and passed == len(results):
        print('SELF-TEST PASS')
        return 0
    print('SELF-TEST FAIL')
    return 1


if __name__ == '__main__':
    sys.exit(main())

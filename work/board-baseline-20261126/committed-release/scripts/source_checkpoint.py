#!/usr/bin/env python3
"""Plan 50 checkpoint tool: package / verify / restore the real source tree.

Why this exists
---------------
Plan 50 section 8 requires a *recoverable* baseline before any edit, at a
cadence of at most 30 minutes while work is in progress.  The repository already
carries many uncommitted user changes, so ``git stash`` / ``reset --hard`` /
``clean`` are forbidden: HEAD is not the real baseline and a restore must keep
every modification the user had.

What one checkpoint contains (all under ``archive/backups/plan50/``)::

    <timestamp>-<checkpoint_id>/
        source.zip            tracked + non-ignored untracked files, byte exact
        source.zip.sha256     digest of the archive itself
        SHA256SUMS            one line per file, same order as the manifest
        manifest.json         identity, git state, per-file digests, phases
        staged.diff           binary-safe ``git diff --cached`` (staged work)
        unstaged.diff         binary-safe ``git diff`` (working tree)
        DONE.json             written only after verify() succeeded

``source.zip`` never contains the archive directory itself: packaging the
backups inside the backups would recurse without bound.

Commands
--------
``create``   package the current tree (``--if-changed`` makes it a no-op when
             nothing changed since the newest checkpoint)
``verify``   re-read the zip and re-hash every entry; only then write DONE.json
``restore``  unpack into an isolated directory (default) or, with ``--apply``,
             restore into the repo using a conservative three-way rule
``list``     print the checkpoint index

Exit codes are meaningful for the PowerShell wrappers: 0 ok, 2 verification
failure, 3 refused/no-op condition, 4 not found.
"""

import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import zipfile

ARCHIVE_RELATIVE = Path('archive') / 'backups' / 'plan50'
CHECKPOINT_ID_PATTERN = re.compile(r'^cp-[0-9a-f]{8}$')
#: Directories that belong to this tool itself or are regenerated: packing them
#: would either recurse or add noise to the identity of the source tree.
EXCLUDED_PREFIXES = (
    'archive/backups/',
    '.pytest_tmp/',
    '.git/',
    # Any pytest ``--basetemp`` directory inside the repo (the Windows ACL
    # workaround).  Naming them one by one let four of them leak into a
    # checkpoint (1049 files instead of 326), which turns a source checkpoint
    # into a copy of scratch output.
    '.pytest_',
)
EXCLUDED_NAME_PARTS = ('/__pycache__/', '/.pytest_cache/', '/.mypy_cache/',
                       '/.pytest_')
ZIP_EPOCH = (1980, 1, 1, 0, 0, 0)


class CheckpointError(RuntimeError):
    def __init__(self, message, code=1):
        super().__init__(message)
        self.code = code


def _now():
    return datetime.datetime.now().astimezone()


def _iso(moment):
    return moment.isoformat(timespec='seconds')


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _run_git(repo, args, check=False):
    """Run git and return bytes; a missing git is data, not a crash."""

    try:
        completed = subprocess.run(
            ['git', '-C', str(repo)] + list(args),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
    except (OSError, ValueError) as error:
        if check:
            raise CheckpointError(f'git 不可用: {error}', 3) from error
        return None
    if completed.returncode != 0:
        if check:
            raise CheckpointError(
                'git ' + ' '.join(args) + ' 失败: '
                + completed.stderr.decode('utf-8', 'replace').strip(), 3)
        return None
    return completed.stdout


def _git_text(repo, args, default=''):
    raw = _run_git(repo, args)
    if raw is None:
        return default
    return raw.decode('utf-8', 'replace').strip()


def _excluded(relative):
    text = relative.replace('\\', '/')
    if any(text == prefix.rstrip('/') or text.startswith(prefix)
           for prefix in EXCLUDED_PREFIXES):
        return True
    padded = '/' + text
    return any(part in padded for part in EXCLUDED_NAME_PARTS)


def enumerate_files(repo):
    """Paths of every file a checkpoint must carry, sorted, repo-relative.

    ``git ls-files`` (tracked) plus ``git ls-files --others --exclude-standard``
    (untracked but not ignored) is exactly "what a clone plus the user's work
    would contain".  Ignored files (build output, credentials) are deliberately
    out of scope; the manifest says so.
    """

    raw = _run_git(repo, ['ls-files', '-z'])
    if raw is None:
        return _walk_files(repo)
    names = [item for item in raw.split(b'\0') if item]
    raw_others = _run_git(repo, ['ls-files', '-z', '--others',
                                '--exclude-standard'])
    if raw_others:
        names.extend(item for item in raw_others.split(b'\0') if item)
    result = []
    seen = set()
    for name in names:
        relative = name.decode('utf-8', 'replace').replace('\\', '/')
        if relative in seen or _excluded(relative):
            continue
        if not (Path(repo) / relative).is_file():
            continue
        seen.add(relative)
        result.append(relative)
    result.sort()
    return result


def _walk_files(repo):
    result = []
    root = Path(repo)
    for path in sorted(root.rglob('*')):
        if not path.is_file():
            continue
        relative = path.relative_to(root).as_posix()
        if _excluded(relative):
            continue
        result.append(relative)
    return result


def _digest_entries(repo, files):
    entries = []
    for relative in files:
        path = Path(repo) / relative
        try:
            size = path.stat().st_size
            digest = file_sha256(path)
        except OSError as error:
            raise CheckpointError(
                f'读取 {relative} 失败，放弃本次检查点: {error}', 2) from error
        entries.append({'path': relative, 'bytes': size, 'sha256': digest})
    return entries


def _tree_digest(entries):
    """One digest over (path, sha256) pairs: the "did anything change" key."""

    digest = hashlib.sha256()
    for entry in entries:
        digest.update(entry['path'].encode('utf-8'))
        digest.update(b'\0')
        digest.update(entry['sha256'].encode('ascii'))
        digest.update(b'\n')
    return digest.hexdigest()


def _checkpoint_dirs(archive):
    if not archive.is_dir():
        return []
    items = []
    for path in archive.iterdir():
        if path.is_dir() and (path / 'manifest.json').is_file():
            items.append(path)
    items.sort(key=lambda item: (item.name.split('-')[0], item.name))
    return items


def load_manifest(directory):
    path = Path(directory) / 'manifest.json'
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            return json.load(handle)
    except (OSError, json.JSONDecodeError) as error:
        raise CheckpointError(f'读取 manifest 失败: {error}', 2) from error


def _new_checkpoint_id(moment):
    # The directory already carries the timestamp: the id only has to be
    # unique and short, and stable enough to type on a terminal.
    del moment
    return 'cp-' + os.urandom(4).hex()


def _write_json(path, payload):
    temporary = Path(str(path) + '.tmp')
    temporary.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')
    os.replace(temporary, path)


def _write_diff(repo, args, target):
    raw = _run_git(repo, args)
    if raw is None:
        target.write_bytes(b'')
        return 0
    target.write_bytes(raw)
    return len(raw)


def _clean_archive_name(name):
    if name[:1] in ('/', '\\') or ':' in name or '..' in name.split('/'):
        raise CheckpointError(f'归档内路径不安全: {name!r}', 2)
    return name


def create(repo, reason, phase='', parent=None, if_changed=False,
           session_files=None, archive_root=None):
    repo = Path(repo).resolve()
    archive = (Path(archive_root).resolve() if archive_root
               else repo / ARCHIVE_RELATIVE)
    if not repo.is_dir():
        raise CheckpointError(f'仓库不存在: {repo}', 4)
    moment = _now()
    files = enumerate_files(repo)
    if not files:
        raise CheckpointError('没有可备份的文件', 3)
    entries = _digest_entries(repo, files)
    digest = _tree_digest(entries)
    previous = _checkpoint_dirs(archive)
    parent_manifest = None
    if parent:
        parent_dir = archive / parent if (archive / parent).is_dir() else Path(parent)
        if not (parent_dir / 'manifest.json').is_file():
            raise CheckpointError(f'父检查点不存在: {parent}', 4)
        parent_manifest = load_manifest(parent_dir)
    elif previous:
        parent_manifest = load_manifest(previous[-1])

    if if_changed and previous:
        latest = load_manifest(previous[-1])
        if latest.get('tree_digest') == digest:
            return {
                'skipped': True,
                'reason': 'no_source_changes',
                'tree_digest': digest,
                'latest': previous[-1].name,
            }

    checkpoint_id = _new_checkpoint_id(moment)
    directory = archive / f'{moment.strftime("%Y%m%d-%H%M%S")}-{checkpoint_id}'
    directory.mkdir(parents=True, exist_ok=False)
    zip_path = directory / 'source.zip'
    previous_paths = {
        item['path'] for item in (parent_manifest or {}).get('entries', [])}
    current_paths = {item['path'] for item in entries}
    created = []

    def _fail(message, code=2):
        # A half-written checkpoint must never look usable: remove the directory
        # but keep any earlier, already verified checkpoints untouched.
        shutil.rmtree(directory, ignore_errors=True)
        raise CheckpointError(message, code)

    try:
        with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED,
                             compresslevel=6) as archive_file:
            for entry in entries:
                info = zipfile.ZipInfo(_clean_archive_name(entry['path']),
                                       date_time=ZIP_EPOCH)
                info.compress_type = zipfile.ZIP_DEFLATED
                info.external_attr = 0o644 << 16
                with open(repo / entry['path'], 'rb') as handle:
                    archive_file.writestr(info, handle.read())
        created.append(zip_path)
        zip_digest = file_sha256(zip_path)
        (directory / 'source.zip.sha256').write_text(
            f'{zip_digest}  source.zip\n', encoding='ascii')
        created.append(directory / 'source.zip.sha256')
        sums = ''.join(
            f'{entry["sha256"]}  {entry["path"]}\n' for entry in entries)
        (directory / 'SHA256SUMS').write_text(sums, encoding='utf-8')
        created.append(directory / 'SHA256SUMS')
        staged_bytes = _write_diff(
            repo, ['diff', '--binary', '--cached'], directory / 'staged.diff')
        created.append(directory / 'staged.diff')
        unstaged_bytes = _write_diff(
            repo, ['diff', '--binary'], directory / 'unstaged.diff')
        created.append(directory / 'unstaged.diff')
        status = _git_text(repo, ['status', '--porcelain=v1', '--untracked-files=all'])
        head = _git_text(repo, ['rev-parse', 'HEAD'])
        head_subject = _git_text(repo, ['log', '-1', '--pretty=%s'])
        branch = _git_text(repo, ['rev-parse', '--abbrev-ref', 'HEAD'])
        manifest = {
            'schema': 's100.source-checkpoint/1',
            'checkpoint_id': checkpoint_id,
            'created_local': _iso(moment),
            'created_utc': _iso(moment.astimezone(datetime.timezone.utc)),
            'reason': str(reason or ''),
            'phase': str(phase or ''),
            'parent_checkpoint': (parent_manifest or {}).get('checkpoint_id'),
            'parent_directory': (
                None if parent_manifest is None
                else next((item.name for item in previous
                           if load_manifest(item).get('checkpoint_id')
                           == parent_manifest.get('checkpoint_id')), None)),
            'repo': str(repo),
            'scope': ('git tracked + non-ignored untracked files; ignored '
                      'files, .git objects and board runtime data excluded'),
            'archive_directory': ARCHIVE_RELATIVE.as_posix(),
            'file_count': len(entries),
            'total_bytes': sum(entry['bytes'] for entry in entries),
            'tree_digest': digest,
            'entries': entries,
            'present': sorted(current_paths),
            'deleted_since_parent': sorted(previous_paths - current_paths),
            'added_since_parent': sorted(current_paths - previous_paths),
            'git': {
                'head': head,
                'head_subject': head_subject,
                'branch': branch,
                'status_porcelain': status,
                'staged_diff_bytes': staged_bytes,
                'unstaged_diff_bytes': unstaged_bytes,
                'available': _run_git(repo, ['rev-parse', '--git-dir'])
                is not None,
            },
            'session_files': sorted(
                str(item).replace('\\', '/') for item in (session_files or [])),
            'source_zip_sha256': zip_digest,
            'verified': False,
            'verified_restore': False,
        }
        _write_json(directory / 'manifest.json', manifest)
        created.append(directory / 'manifest.json')
    except CheckpointError:
        raise
    except Exception as error:  # noqa: BLE001 - any failure breaks the checkpoint
        _fail(f'打包失败: {type(error).__name__}: {error}', 2)

    verification = verify(directory, write_done=False)
    if not verification['ok']:
        _fail('打包后校验失败: ' + '; '.join(verification['problems']), 2)
    manifest['verified'] = True
    _write_json(directory / 'manifest.json', manifest)
    _write_json(directory / 'DONE.json', {
        'checkpoint_id': checkpoint_id,
        'verified_at': _iso(_now()),
        'files_verified': verification['files_verified'],
        'zip_verified': verification['zip_verified'],
        'verified_restore': False,
        'note': ('source content verified; verified_restore becomes true only '
                 'after a rehearsal restore into an isolated directory'),
    })
    return {
        'skipped': False,
        'checkpoint_id': checkpoint_id,
        'directory': str(directory),
        'file_count': len(entries),
        'tree_digest': digest,
        'source_zip_sha256': manifest['source_zip_sha256'],
        'verified': True,
        'parent_checkpoint': manifest['parent_checkpoint'],
    }


def resolve_checkpoint(archive, name):
    if not name:
        candidates = _checkpoint_dirs(archive)
        if not candidates:
            raise CheckpointError('没有任何检查点', 4)
        return candidates[-1]
    path = Path(name)
    if path.is_dir() and (path / 'manifest.json').is_file():
        return path
    candidate = archive / name
    if candidate.is_dir() and (candidate / 'manifest.json').is_file():
        return candidate
    matches = [item for item in _checkpoint_dirs(archive)
               if item.name == name
               or load_manifest(item).get('checkpoint_id') == name]
    if not matches:
        raise CheckpointError(f'找不到检查点: {name}', 4)
    return matches[-1]


def verify(directory, write_done=True):
    directory = Path(directory)
    manifest = load_manifest(directory)
    problems = []
    zip_path = directory / 'source.zip'
    files_verified = 0
    zip_verified = False
    if not zip_path.is_file():
        return {'ok': False, 'problems': ['缺少 source.zip'],
                'files_verified': 0, 'zip_verified': False}
    recorded = manifest.get('source_zip_sha256')
    actual_zip = file_sha256(zip_path)
    zip_verified = recorded == actual_zip
    if not zip_verified:
        problems.append('source.zip 摘要与 manifest 不一致')
    expected = {entry['path']: entry for entry in manifest.get('entries', [])}
    seen = set()
    try:
        with zipfile.ZipFile(zip_path) as archive_file:
            bad = archive_file.testzip()
            if bad is not None:
                problems.append(f'ZIP 完整性失败: {bad}')
            for info in archive_file.infolist():
                relative = info.filename.replace('\\', '/')
                if relative not in expected:
                    problems.append(f'归档含未记录文件: {relative}')
                    continue
                digest = hashlib.sha256(archive_file.read(info)).hexdigest()
                if digest != expected[relative]['sha256']:
                    problems.append(f'文件摘要不一致: {relative}')
                seen.add(relative)
                files_verified += 1
    except (zipfile.BadZipFile, OSError) as error:
        problems.append(f'读取归档失败: {error}')
    missing = sorted(set(expected) - seen)
    if missing:
        problems.append('归档缺少文件: ' + ', '.join(missing[:5]))
    sums_line_count = 0
    sums_path = directory / 'SHA256SUMS'
    if sums_path.is_file():
        for line in sums_path.read_text(encoding='utf-8').splitlines():
            if line.strip():
                sums_line_count += 1
        if sums_line_count != len(expected):
            problems.append('SHA256SUMS 行数与 manifest 不一致')
    else:
        problems.append('缺少 SHA256SUMS')
    result = {
        'ok': not problems,
        'checkpoint_id': manifest.get('checkpoint_id'),
        'files_verified': files_verified,
        'zip_verified': zip_verified,
        'problems': problems,
    }
    if result['ok'] and write_done:
        existing = directory / 'DONE.json'
        payload = {}
        if existing.is_file():
            try:
                payload = json.loads(existing.read_text(encoding='utf-8'))
            except (OSError, json.JSONDecodeError):
                payload = {}
        payload.update({
            'checkpoint_id': manifest.get('checkpoint_id'),
            'verified_at': _iso(_now()),
            'files_verified': files_verified,
            'zip_verified': True,
            'verified_restore': bool(payload.get('verified_restore', False)),
        })
        _write_json(existing, payload)
    return result


def _read_member(archive_file, relative):
    return hashlib.sha256(archive_file.read(relative)).hexdigest()


def restore(directory, dest, apply_mode=False, force=False, dry_run=False):
    """Restore one checkpoint into ``dest`` (or the repo with ``apply_mode``).

    The conservative rule is the point of this command.  A checkpoint is a
    *record of a past state*, not an authority over later work:

    * a file whose current content equals the recorded content is already fine;
    * a file that is missing is written;
    * a file that differs is only written when ``force`` is set (the caller
      proved this session owns it) -- otherwise the conflict is reported and
      the file is left alone;
    * nothing is deleted unless the caller explicitly asks with ``--remove``.
    """

    directory = Path(directory)
    verify_result = verify(directory, write_done=False)
    if not verify_result['ok']:
        raise CheckpointError(
            '检查点未通过校验，拒绝恢复: '
            + '; '.join(verify_result['problems']), 2)
    manifest = load_manifest(directory)
    dest = Path(dest).resolve()
    zip_path = directory / 'source.zip'
    restored, skipped, conflicts = [], [], []
    with zipfile.ZipFile(zip_path) as archive_file:
        for entry in manifest.get('entries', []):
            relative = entry['path']
            target = dest / relative
            current = None
            if target.is_file():
                current = file_sha256(target)
            if current == entry['sha256']:
                skipped.append(relative)
                continue
            if current is not None and not force:
                conflicts.append({
                    'path': relative,
                    'current_sha256': current,
                    'checkpoint_sha256': entry['sha256'],
                })
                continue
            if not dry_run:
                target.parent.mkdir(parents=True, exist_ok=True)
                data = archive_file.read(relative)
                temporary = target.with_name(target.name + '.restore-tmp')
                temporary.write_bytes(data)
                os.replace(temporary, target)
            restored.append(relative)
    if not dry_run and not conflicts:
        # Byte-level proof that the destination now equals the checkpoint.
        mismatched = []
        with zipfile.ZipFile(zip_path) as archive_file:
            for entry in manifest.get('entries', []):
                target = dest / entry['path']
                if not target.is_file():
                    mismatched.append(entry['path'])
                    continue
                if file_sha256(target) != entry['sha256']:
                    mismatched.append(entry['path'])
        if mismatched:
            raise CheckpointError(
                '恢复后逐文件校验失败: ' + ', '.join(mismatched[:5]), 2)
    return {
        'ok': not conflicts,
        'checkpoint_id': manifest.get('checkpoint_id'),
        'dest': str(dest),
        'restored': restored,
        'already_equal': skipped,
        'conflicts': conflicts,
        'dry_run': bool(dry_run),
        'apply_mode': bool(apply_mode),
    }


def mark_restore_verified(directory, evidence):
    directory = Path(directory)
    done_path = directory / 'DONE.json'
    payload = {}
    if done_path.is_file():
        try:
            payload = json.loads(done_path.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError):
            payload = {}
    payload.update({
        'verified_restore': True,
        'restore_verified_at': _iso(_now()),
        'restore_evidence': evidence,
    })
    _write_json(done_path, payload)
    manifest = load_manifest(directory)
    manifest['verified_restore'] = True
    manifest['restore_evidence'] = evidence
    _write_json(directory / 'manifest.json', manifest)
    return payload


def list_checkpoints(archive):
    items = []
    for path in _checkpoint_dirs(archive):
        manifest = load_manifest(path)
        done = (path / 'DONE.json').is_file()
        items.append({
            'directory': path.name,
            'checkpoint_id': manifest.get('checkpoint_id'),
            'created_local': manifest.get('created_local'),
            'reason': manifest.get('reason'),
            'phase': manifest.get('phase'),
            'parent': manifest.get('parent_checkpoint'),
            'file_count': manifest.get('file_count'),
            'tree_digest': manifest.get('tree_digest'),
            'verified': bool(manifest.get('verified')),
            'done_marker': done,
            'verified_restore': bool(manifest.get('verified_restore')),
        })
    return items


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Plan 50 source checkpoint create/verify/restore')
    parser.add_argument('--repo', default=str(Path(__file__).resolve()
                                              .parents[1]))
    parser.add_argument('--archive', default=None)
    sub = parser.add_subparsers(dest='command', required=True)

    create_parser = sub.add_parser('create')
    create_parser.add_argument('--reason', default='')
    create_parser.add_argument('--phase', default='')
    create_parser.add_argument('--parent', default=None)
    create_parser.add_argument('--if-changed', action='store_true')
    create_parser.add_argument('--session-file', action='append', default=[])

    verify_parser = sub.add_parser('verify')
    verify_parser.add_argument('--checkpoint', default=None)

    restore_parser = sub.add_parser('restore')
    restore_parser.add_argument('--checkpoint', default=None)
    restore_parser.add_argument('--dest', required=True)
    restore_parser.add_argument('--apply', action='store_true')
    restore_parser.add_argument('--force', action='store_true')
    restore_parser.add_argument('--dry-run', action='store_true')
    restore_parser.add_argument('--mark-verified', action='store_true')
    restore_parser.add_argument('--summary', action='store_true')

    list_parser = sub.add_parser('list')
    list_parser.add_argument('--json', action='store_true')

    args = parser.parse_args(argv)
    repo = Path(args.repo).resolve()
    archive = (Path(args.archive).resolve() if args.archive
               else repo / ARCHIVE_RELATIVE)
    try:
        if args.command == 'create':
            result = create(repo, args.reason, args.phase, args.parent,
                            args.if_changed, args.session_file,
                            archive_root=archive)
        elif args.command == 'verify':
            directory = resolve_checkpoint(archive, args.checkpoint)
            result = verify(directory)
            result['directory'] = str(directory)
        elif args.command == 'restore':
            directory = resolve_checkpoint(archive, args.checkpoint)
            result = restore(directory, args.dest, args.apply, args.force,
                             args.dry_run)
            if args.mark_verified and result['ok'] and not args.dry_run:
                payload = mark_restore_verified(directory, {
                    'dest': result['dest'],
                    'restored_count': len(result['restored']),
                })
                result['done'] = payload
            if args.summary:
                result = {
                    'ok': result['ok'],
                    'checkpoint_id': result['checkpoint_id'],
                    'dest': result['dest'],
                    'restored_count': len(result['restored']),
                    'already_equal_count': len(result['already_equal']),
                    'conflicts': [item['path'] for item in result['conflicts']],
                    'dry_run': result['dry_run'],
                    'verified_restore': bool(
                        (result.get('done') or {}).get('verified_restore')),
                }
        else:
            result = list_checkpoints(archive)
    except CheckpointError as error:
        print(json.dumps({'ok': False, 'error': str(error)}, ensure_ascii=False))
        return error.code
    print(json.dumps(result, ensure_ascii=False))
    if isinstance(result, dict) and result.get('ok') is False:
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())

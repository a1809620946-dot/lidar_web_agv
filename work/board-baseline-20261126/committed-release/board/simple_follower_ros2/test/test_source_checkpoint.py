"""Plan 50 D0: the source checkpoint tool must be provably recoverable.

These tests never touch the real repository: every case builds a throwaway git
repository in ``tmp_path`` so a bug here can only damage the fixture.  They
cover the acceptance matrix of plan section 10.5: staged / unstaged /
untracked / deleted / later foreign modifications, a corrupted archive, the
``--if-changed`` no-op, the 30-minute guard's decision log, and the isolated
restore drill that must reproduce bytes exactly while keeping external changes.
"""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import zipfile

import pytest

def _repo_root():
    for candidate in Path(__file__).resolve().parents:
        if (candidate / 'scripts' / 'source_checkpoint.py').is_file():
            return candidate
    raise RuntimeError('repository root with scripts/source_checkpoint.py not found')


SCRIPTS = _repo_root() / 'scripts'
sys.path.insert(0, str(SCRIPTS))

import checkpoint_watch  # noqa: E402
import source_checkpoint  # noqa: E402


def _git(repo, *args):
    return subprocess.run(
        ['git', '-C', str(repo)] + list(args),
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True).stdout


def _init_repo(tmp_path, files):
    repo = tmp_path / 'repo'
    repo.mkdir()
    _git(repo, 'init', '-q')
    _git(repo, 'config', 'user.email', 'test@example.invalid')
    _git(repo, 'config', 'user.name', 'Plan50 Test')
    (repo / '.gitignore').write_text('build/\n*.log\n', encoding='utf-8')
    for name, text in files.items():
        target = repo / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding='utf-8')
    _git(repo, 'add', '-A')
    _git(repo, 'commit', '-q', '-m', 'baseline')
    return repo


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _latest(archive):
    directories = source_checkpoint._checkpoint_dirs(archive)
    assert directories, 'expected at least one checkpoint'
    return directories[-1]


def test_create_verify_and_no_recursion(tmp_path):
    repo = _init_repo(tmp_path, {'pkg/a.py': 'A = 1\n', 'docs/b.md': 'doc\n'})
    (repo / 'untracked new.txt').write_text('user work\n', encoding='utf-8')
    (repo / 'build').mkdir()
    (repo / 'build/ignored.txt').write_text('not source\n', encoding='utf-8')

    result = source_checkpoint.create(repo, 'case one', phase='D0')
    assert result['verified'] is True
    directory = Path(result['directory'])
    manifest = json.loads((directory / 'manifest.json').read_text('utf-8'))
    paths = [entry['path'] for entry in manifest['entries']]
    assert 'pkg/a.py' in paths
    assert 'untracked new.txt' in paths
    assert 'build/ignored.txt' not in paths
    assert not any(path.startswith('archive/backups/') for path in paths)
    assert (directory / 'DONE.json').is_file()
    assert manifest['git']['head']
    assert manifest['file_count'] == len(paths)
    assert manifest['tree_digest']

    # Two consecutive packages of a changing tree must not contain the archive.
    (repo / 'pkg/a.py').write_text('A = 2\n', encoding='utf-8')
    second = source_checkpoint.create(repo, 'case two', phase='D0')
    manifest_two = json.loads(
        (Path(second['directory']) / 'manifest.json').read_text('utf-8'))
    assert not any(item['path'].startswith('archive/')
                   for item in manifest_two['entries'])
    assert manifest_two['parent_checkpoint'] == manifest['checkpoint_id']
    assert manifest_two['deleted_since_parent'] == []
    assert manifest_two['added_since_parent'] == []


def test_staged_unstaged_untracked_deleted_are_recorded(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n', 'b.py': 'two\n',
                                 'gone.py': 'old\n'})
    (repo / 'a.py').write_text('one staged\n', encoding='utf-8')
    _git(repo, 'add', 'a.py')
    (repo / 'b.py').write_text('two unstaged\n', encoding='utf-8')
    (repo / 'new.py').write_text('new\n', encoding='utf-8')
    (repo / 'gone.py').unlink()

    result = source_checkpoint.create(repo, 'dirty tree')
    directory = Path(result['directory'])
    manifest = json.loads((directory / 'manifest.json').read_text('utf-8'))
    assert manifest['git']['staged_diff_bytes'] > 0
    assert manifest['git']['unstaged_diff_bytes'] > 0
    assert 'gone.py' not in [entry['path'] for entry in manifest['entries']]
    assert 'new.py' in [entry['path'] for entry in manifest['entries']]

    # A deletion that happens *after* a checkpoint must be reported against it.
    (repo / 'b.py').unlink()
    later = source_checkpoint.create(repo, 'after delete recorded')
    later_manifest = json.loads(
        (Path(later['directory']) / 'manifest.json').read_text('utf-8'))
    assert 'b.py' in later_manifest['deleted_since_parent']


def test_if_changed_is_a_noop_then_creates(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n'})
    first = source_checkpoint.create(repo, 'first')
    assert first['skipped'] is False
    same = source_checkpoint.create(
        repo, 'periodic', if_changed=True)
    assert same['skipped'] is True
    assert same['reason'] == 'no_source_changes'
    (repo / 'a.py').write_text('two\n', encoding='utf-8')
    changed = source_checkpoint.create(repo, 'periodic', if_changed=True)
    assert changed['skipped'] is False


def test_verify_detects_a_corrupted_member(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n'})
    result = source_checkpoint.create(repo, 'verify me')
    directory = Path(result['directory'])
    zip_path = directory / 'source.zip'
    with zipfile.ZipFile(zip_path) as archive:
        entries = [(info.filename, archive.read(info.filename))
                   for info in archive.infolist()]
    with zipfile.ZipFile(zip_path, 'w') as archive:
        for name, data in entries:
            archive.writestr(name, data.replace(b'one', b'TWO'))
    verification = source_checkpoint.verify(directory, write_done=False)
    assert verification['ok'] is False
    assert any('摘要不一致' in problem or 'source.zip' in problem
               for problem in verification['problems'])
    assert source_checkpoint.main(
        ['--repo', str(repo), 'verify']) == 2


def test_restore_drill_is_byte_exact_and_keeps_foreign_changes(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n', 'b.py': 'two\n'})
    result = source_checkpoint.create(repo, 'restore drill')
    directory = Path(result['directory'])
    checkpoint = source_checkpoint.load_manifest(directory)

    drill = tmp_path / 'isolated'
    drill.mkdir()
    restored = source_checkpoint.restore(directory, drill)
    assert restored['ok'] is True
    assert restored['conflicts'] == []
    for entry in checkpoint['entries']:
        assert _sha(drill / entry['path']) == entry['sha256']

    # A later, foreign modification must not be silently overwritten.
    (drill / 'a.py').write_text('user changed after checkpoint\n',
                                encoding='utf-8')
    blocked = source_checkpoint.restore(directory, drill)
    assert blocked['ok'] is False
    assert [item['path'] for item in blocked['conflicts']] == ['a.py']
    assert (drill / 'a.py').read_text('utf-8') == (
        'user changed after checkpoint\n')

    forced = source_checkpoint.restore(directory, drill, force=True)
    assert forced['ok'] is True
    by_path = {entry['path']: entry for entry in checkpoint['entries']}
    assert _sha(drill / 'a.py') == by_path['a.py']['sha256']

    marked = source_checkpoint.mark_restore_verified(
        directory, {'dest': str(drill)})
    assert marked['verified_restore'] is True
    assert json.loads((directory / 'manifest.json').read_text(
        'utf-8'))['verified_restore'] is True


def test_guard_respects_max_age_and_logs_decisions(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n'})
    archive = repo / source_checkpoint.ARCHIVE_RELATIVE
    state = tmp_path / 'guard-state'
    code = checkpoint_watch.main([
        '--repo', str(repo), '--interval', '1', '--max-age', '0',
        '--state-dir', str(state), '--once',
    ])
    assert code == 0
    assert source_checkpoint._checkpoint_dirs(archive)
    log = (state / 'checkpoint-guard.log').read_text('utf-8')
    assert 'checkpoint created' in log
    assert 'guard stopped' in log
    assert not (state / 'checkpoint-guard.pid').exists()


def test_guard_survives_a_failing_checkpoint(tmp_path, monkeypatch):
    repo = _init_repo(tmp_path, {'a.py': 'one\n'})
    state = tmp_path / 'guard-state'

    def boom(*_args, **_kwargs):
        raise source_checkpoint.CheckpointError('disk full (simulated)', 2)

    monkeypatch.setattr(source_checkpoint, 'create', boom)
    monkeypatch.setattr(checkpoint_watch.source_checkpoint, 'create', boom)
    code = checkpoint_watch.main([
        '--repo', str(repo), '--interval', '1', '--max-age', '0',
        '--state-dir', str(state), '--once',
    ])
    assert code == 0
    log = (state / 'checkpoint-guard.log').read_text('utf-8')
    assert 'checkpoint FAILED: disk full (simulated)' in log
    assert 'guard stopped' in log


def test_verify_requires_a_readable_archive(tmp_path):
    repo = _init_repo(tmp_path, {'a.py': 'one\n'})
    result = source_checkpoint.create(repo, 'break the zip')
    directory = Path(result['directory'])
    (directory / 'source.zip').write_bytes(b'not a zip at all')
    verification = source_checkpoint.verify(directory, write_done=False)
    assert verification['ok'] is False
    assert any('source.zip 摘要' in problem
               or '读取归档失败' in problem
               for problem in verification['problems'])


def test_archive_path_traversal_is_refused(tmp_path):
    with pytest.raises(source_checkpoint.CheckpointError):
        source_checkpoint._clean_archive_name('../escape.txt')
    with pytest.raises(source_checkpoint.CheckpointError):
        source_checkpoint._clean_archive_name('/absolute.txt')

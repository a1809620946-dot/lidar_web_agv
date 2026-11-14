#!/usr/bin/env python3
"""Plan 50 §8.4/§10.5 + plan 54 G1/G2: verify the object that is deployed.

The existing board deploy script copies sources and (with ``-Build``) rebuilds.
What it did **not** provide was a staged package whose identity can be verified
before it is published, proof that the rollback checkpoint is readable, or a
statement of what a rollback will and will not restore.  This tool adds those,
and it never starts, stops or restarts a service.

Plan 54 changed what "the package" means
----------------------------------------
The old ``stage`` copied a hard-coded 34-file list while the deploy script
packaged the *whole* source tree, so the verified object and the uploaded object
were not the same.  ``stage`` now mirrors the real release tree (both ROS
packages, every file that the archive contains) and ``build`` produces the very
tar that ``deploy-to-board`` uploads, then verifies that tar member by member.

Commands
--------
``stage``   copy the complete release tree into a directory that is *not* on the
            active Python import path and write ``release_manifest.json``
``verify``  verify a staged tree or a final ``.tar.gz``: every listed member's
            bytes, the recomputed implementation id, the fixed install-metadata
            set and the staged config template
``build``   build the final archive from the staged tree and verify that same
            archive before anyone uploads it
``rollback`` print the rollback plan for a checkpoint: which files differ now,
            which would be restored, and the explicit statement that the mission
            database is *not* rolled back

Exit codes: 0 ok, 2 verification failed, 3 refused precondition, 4 not found.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import sys
import tarfile
import tempfile

REPO = Path(__file__).resolve().parents[1]
BOARD = REPO / 'board'
PACKAGE = BOARD / 'simple_follower_ros2' / 'simple_follower_ros2'
sys.path.insert(0, str(REPO / 'scripts'))
sys.path.insert(0, str(REPO / 'board' / 'simple_follower_ros2'))

import source_checkpoint  # noqa: E402
from simple_follower_ros2 import implementation_id  # noqa: E402

TEMPLATE_RELATIVE = ('simple_follower_ros2/parameters/'
                     'line_stop_v2.template.json')


class PreflightError(RuntimeError):
    def __init__(self, message, code=3):
        super().__init__(message)
        self.code = code


def _sha(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 16), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _copy_release_tree(target, packages):
    entries = implementation_id.release_inventory(BOARD)
    copied = 0
    for relative, source in entries:
        if PurePosixPath(relative).parts[0] not in packages:
            continue
        destination = target / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
        copied += 1
    return copied


def stage(target, packages=None):
    """Stage the complete release tree; return its release manifest."""

    target = Path(target).resolve()
    packages = tuple(packages or implementation_id.RELEASE_PACKAGES)
    unknown = [name for name in packages
               if name not in implementation_id.RELEASE_PACKAGES]
    if unknown:
        raise PreflightError(f'未知发布包: {", ".join(unknown)}', 3)
    if target.exists() and any(target.iterdir()):
        raise PreflightError(
            f'暂存目录非空，拒绝覆盖: {target}', 3)
    missing = implementation_id.missing_files(PACKAGE)
    if missing:
        raise PreflightError(
            '运行源不完整，拒绝暂存: ' + ', '.join(missing), 2)
    missing_metadata = implementation_id.missing_install_metadata(BOARD)
    if missing_metadata:
        raise PreflightError(
            '安装元数据不完整，拒绝暂存: ' + ', '.join(missing_metadata), 2)
    target.mkdir(parents=True, exist_ok=True)
    copied = _copy_release_tree(target, packages)
    if copied == 0:
        raise PreflightError('没有复制任何发布文件', 2)
    staged_package = target / implementation_id.PACKAGE_RELATIVE
    if not staged_package.is_dir():
        raise PreflightError(
            f'暂存树缺少控制包: {staged_package}', 2)
    # Regenerate the runtime manifest *inside the staged tree*: its bytes are
    # then part of the release listing, and the identity is recomputed from the
    # copied files rather than trusted from the source tree.
    implementation_id.write_manifest(root=staged_package)
    payload = implementation_id.release_manifest(
        target, implementation_id_value=implementation_id
        .compute_implementation_id(staged_package))
    payload['ok'] = True
    implementation_id.write_release_manifest(
        target / implementation_id.RELEASE_MANIFEST_NAME, payload)
    return payload


def _load_release_manifest(staging):
    manifest_path = Path(staging) / implementation_id.RELEASE_MANIFEST_NAME
    if not manifest_path.is_file():
        raise PreflightError(
            f'暂存目录缺少 {implementation_id.RELEASE_MANIFEST_NAME}: '
            f'{staging}', 4)
    try:
        manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as error:
        raise PreflightError(f'发布清单无法解析: {error}', 2) from error
    if manifest.get('schema') != implementation_id.RELEASE_SCHEMA:
        raise PreflightError(
            '发布清单 schema 不是 '
            f'{implementation_id.RELEASE_SCHEMA}: {manifest.get("schema")!r}',
            2)
    return manifest


def _verify_listed_files(staging, manifest, problems):
    listed = set()
    for entry in manifest.get('files', []):
        relative = entry.get('path')
        if not isinstance(relative, str) or not relative:
            problems.append('发布清单包含无效文件条目')
            continue
        listed.add(relative)
        target = Path(staging) / relative
        if not target.is_file():
            problems.append(f'暂存文件缺失: {relative}')
            continue
        if entry.get('bytes') is not None and target.stat().st_size != int(
                entry['bytes']):
            problems.append(f'暂存文件大小不一致: {relative}')
        if _sha(target) != entry.get('sha256'):
            problems.append(f'暂存文件摘要不一致: {relative}')
    actual = {name for name, _path in implementation_id.release_inventory(
        staging)}
    missing_from_tree = sorted(listed - actual)
    if missing_from_tree:
        problems.append('发布清单列出但树中不存在: '
                        + ', '.join(missing_from_tree))
    unlisted = sorted(actual - listed)
    if unlisted:
        problems.append('暂存树包含清单未列出的文件: ' + ', '.join(unlisted))
    return listed


def _verify_install_metadata(staging, manifest, problems):
    required = set(implementation_id.INSTALL_METADATA)
    entries = manifest.get('install_metadata')
    if not isinstance(entries, list) or not entries:
        problems.append('release_manifest 缺少安装元数据清单或清单为空')
        return
    recorded = {entry.get('path'): entry for entry in entries
                if isinstance(entry, dict)}
    missing = sorted(required - set(recorded))
    extra = sorted(set(recorded) - required)
    if missing:
        problems.append('安装元数据缺项: ' + ', '.join(missing))
    if extra:
        problems.append('安装元数据含非必需项: ' + ', '.join(extra))
    for relative in sorted(required & set(recorded)):
        target = Path(staging) / relative
        entry = recorded[relative]
        if not target.is_file():
            problems.append(f'安装元数据未随产物发布: {relative}')
            continue
        if entry.get('bytes') is not None and target.stat().st_size != int(
                entry['bytes']):
            problems.append(f'安装元数据大小不一致: {relative}')
        if entry.get('sha256') != _sha(target):
            problems.append(f'安装元数据摘要不一致: {relative}')


def _verify_tree(staging, manifest, problems):
    package_root = Path(staging) / manifest.get(
        'package_root', implementation_id.PACKAGE_RELATIVE)
    if not package_root.is_dir():
        problems.append(f'暂存树缺少控制包目录: {package_root}')
        return None
    actual_id = implementation_id.compute_implementation_id(package_root)
    declared_id = manifest.get('implementation_id')
    if actual_id != declared_id:
        problems.append(
            '发布清单声明的实现版本与暂存实际字节不一致: '
            f'{declared_id} != {actual_id}')
    return actual_id


def _config_health(template=None):
    """Parse the template that is about to be released, never the repo one."""

    path = Path(template) if template is not None else (
        BOARD / 'simple_follower_ros2' / 'parameters'
        / 'line_stop_v2.template.json')
    if not path.is_file():
        return False, f'缺少配置模板: {path}'
    from simple_follower_ros2.ordinary_arrival import (
        LineStopConfig, line_stop_config_from_dict)
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
        config = line_stop_config_from_dict(data, source_path=str(path))
        if not isinstance(config, LineStopConfig):
            return False, '模板未按 V2 结构解析'
        if config.site_ready():
            return False, '模板不应是 site_ready（未实测参数必须阻止准入）'
    except Exception as error:  # noqa: BLE001 - reported as a problem
        return False, f'模板无法解析: {error}'
    return True, 'ok'


def verify(staging, checkpoint, archive, require_declared=True):
    problems = []
    staged = None
    actual_id = None
    config_state = 'ok'
    if staging:
        staging = Path(staging).resolve()
        manifest = _load_release_manifest(staging)
        staged = manifest.get('implementation_id')
        _verify_listed_files(staging, manifest, problems)
        _verify_install_metadata(staging, manifest, problems)
        actual_id = _verify_tree(staging, manifest, problems)
        healthy, health = _config_health(
            staging / TEMPLATE_RELATIVE)
        config_state = health
        if not healthy:
            problems.append(health)
        # The staging directory must not already be importable.
        for entry in sys.path:
            try:
                if Path(entry or '.').resolve() == staging:
                    problems.append('暂存目录已经位于 sys.path 上')
            except OSError:
                continue
    live_missing = implementation_id.missing_files(PACKAGE)
    if live_missing:
        problems.append('当前源码缺少必需运行文件: ' + ', '.join(live_missing))
    live = implementation_id.compute_implementation_id(PACKAGE)
    declared = implementation_id.load_declared()
    declared_match = (declared or {}).get('implementation_id') == live
    if declared is None:
        problems.append('仓库缺少 implementation_manifest.json')
    elif not declared_match and require_declared:
        problems.append(
            '声明的发行版本与当前源码不一致（源码有未发布的修改）: '
            f'{(declared or {}).get("implementation_id")} != {live}')
    if staging and staged and staged != live:
        problems.append(
            '暂存包与当前源码的 implementation_id 不一致: '
            f'{staged} != {live}')
    if staging and actual_id is not None and actual_id != live:
        problems.append(
            '暂存包实际字节与当前源码的 implementation_id 不一致: '
            f'{actual_id} != {live}')
    rollback = None
    if checkpoint:
        directory = source_checkpoint.resolve_checkpoint(archive, checkpoint)
        result = source_checkpoint.verify(directory, write_done=False)
        rollback = {
            'checkpoint': result.get('checkpoint_id'),
            'directory': str(directory),
            'ok': result['ok'],
            'files_verified': result['files_verified'],
            'problems': result['problems'],
        }
        if not result['ok']:
            problems.append('回滚检查点未通过校验: '
                            + '; '.join(result['problems']))
    return {
        'ok': not problems,
        'problems': problems,
        'staged_implementation_id': staged,
        'staged_recomputed_implementation_id': actual_id,
        'live_implementation_id': live,
        'declared_implementation_id': (declared or {}).get('implementation_id'),
        'declared_match': bool(declared_match),
        'config': config_state,
        'rollback': rollback,
        'services_touched': False,
    }


def _archive_members(archive):
    with tarfile.open(archive, 'r:gz') as handle:
        members = [member for member in handle.getmembers()
                   if member.isfile()]
    names = []
    for member in members:
        path = PurePosixPath(member.name)
        if path.is_absolute() or '..' in path.parts:
            raise PreflightError(
                f'归档包含非法路径: {member.name}', 2)
        if path.parts and path.parts[0] not in (
                'simple_follower_ros2', 'wheeltec_robot_nav2'):
            if path.as_posix() != implementation_id.RELEASE_MANIFEST_NAME:
                raise PreflightError(
                    f'归档包含发布范围之外的文件: {member.name}', 2)
        names.append(path.as_posix())
    return names


def verify_archive(archive, checkpoint=None, require_declared=True):
    archive = Path(archive).resolve()
    if not archive.is_file():
        raise PreflightError(f'归档不存在: {archive}', 4)
    expected_members = _archive_members(archive)
    with tempfile.TemporaryDirectory(prefix='s100-preflight-') as directory:
        extraction = Path(directory)
        with tarfile.open(archive, 'r:gz') as handle:
            for member in handle.getmembers():
                if not (member.isfile() or member.isdir()):
                    continue
                path = PurePosixPath(member.name)
                if path.is_absolute() or '..' in path.parts:
                    raise PreflightError(
                        f'归档包含非法路径: {member.name}', 2)
                handle.extract(member, extraction)
        result = verify(extraction, checkpoint, archive,
                        require_declared=require_declared)
        actual_members = {
            path.relative_to(extraction).as_posix()
            for path in extraction.rglob('*') if path.is_file()}
        missing = sorted(set(expected_members) - actual_members)
        extra = sorted(actual_members - set(expected_members))
        if missing:
            result['problems'].append('归档成员解压后缺失: '
                                      + ', '.join(missing))
        if extra:
            result['problems'].append('归档解压后出现未声明成员: '
                                      + ', '.join(extra))
        result['archive'] = str(archive)
        result['archive_members'] = len(expected_members)
        result['ok'] = not result['problems']
        return result


def build(archive, packages=None):
    """Build the final archive from a staged tree and verify that same file."""

    archive = Path(archive).resolve()
    packages = tuple(packages or implementation_id.RELEASE_PACKAGES)
    if archive.exists():
        archive.unlink()
    with tempfile.TemporaryDirectory(prefix='s100-build-') as directory:
        staging = Path(directory) / 'staging'
        stage(staging, packages)
        archive.parent.mkdir(parents=True, exist_ok=True)
        with tarfile.open(archive, 'w:gz') as handle:
            for package in packages:
                directory_path = staging / package
                if directory_path.is_dir():
                    handle.add(directory_path, arcname=package,
                               filter=_archive_filter)
            handle.add(staging / implementation_id.RELEASE_MANIFEST_NAME,
                       arcname=implementation_id.RELEASE_MANIFEST_NAME)
    result = verify_archive(archive)
    result['archive'] = str(archive)
    return result


def _archive_filter(info):
    parts = PurePosixPath(info.name).parts
    if any(part in implementation_id.EXCLUDED_DIRS for part in parts):
        return None
    if info.name.endswith(('.pyc', '.pyo')):
        return None
    return info


def rollback_plan(checkpoint, archive, repo=None):
    repo = Path(repo).resolve() if repo else REPO
    directory = source_checkpoint.resolve_checkpoint(archive, checkpoint)
    verification = source_checkpoint.verify(directory, write_done=False)
    if not verification['ok']:
        raise PreflightError(
            '检查点不可用，不能作为回滚目标: '
            + '; '.join(verification['problems']), 2)
    manifest = source_checkpoint.load_manifest(directory)
    restore, unchanged, conflicts = [], [], []
    for entry in manifest.get('entries', []):
        target = repo / entry['path']
        if not target.is_file():
            restore.append(entry['path'])
        elif _sha(target) != entry['sha256']:
            conflicts.append(entry['path'])
        else:
            unchanged.append(entry['path'])
    steps = [
        '1. 停止创建新版任务（页面只显示阻塞，不新建运动任务）',
        '2. 让活动任务经原取消/停止确认链路退出，确认无运动后才切代码',
        '3. 用该检查点恢复源码/配置并核对实际加载版本',
        '4. 需要时在同一维护授权下重新构建/重载服务（不在部署脚本里自动做）',
        '5. 记录新产生的任务与事件；任务数据库不随代码回滚',
    ]
    return {
        'ok': True,
        'checkpoint': manifest.get('checkpoint_id'),
        'directory': str(directory),
        'files_in_checkpoint': manifest.get('file_count'),
        'files_identical_now': len(unchanged),
        'files_missing_now': restore,
        'files_differing_now': conflicts,
        'database_rollback': False,
        'database_note': ('代码回滚默认不回滚任务数据库：接入后产生的任务与失败'
                          '证据必须保留（plan section 8.4）'),
        'steps': steps,
        'services_touched': False,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', default=str(REPO))
    parser.add_argument('--checkpoint-archive', default=None)
    sub = parser.add_subparsers(dest='command', required=True)
    stage_parser = sub.add_parser('stage')
    stage_parser.add_argument('--target', required=True)
    stage_parser.add_argument('--package', action='append', default=None)
    verify_parser = sub.add_parser('verify')
    verify_parser.add_argument('--staging', default=None)
    verify_parser.add_argument('--archive', default=None,
                               dest='staged_archive')
    verify_parser.add_argument('--checkpoint', default=None)
    build_parser = sub.add_parser('build')
    build_parser.add_argument('--output', required=True)
    build_parser.add_argument('--package', action='append', default=None)
    rollback_parser = sub.add_parser('rollback')
    rollback_parser.add_argument('--checkpoint', required=True)
    args = parser.parse_args(argv)
    repo = Path(args.repo).resolve()
    checkpoint_archive = (
        Path(args.checkpoint_archive).resolve()
        if args.checkpoint_archive
        else repo / source_checkpoint.ARCHIVE_RELATIVE)
    try:
        if args.command == 'stage':
            result = stage(args.target, args.package)
        elif args.command == 'verify':
            if not args.staging and not args.staged_archive:
                raise PreflightError('verify 需要 --staging 或 --archive', 3)
            if args.staged_archive and not args.staging:
                result = verify_archive(args.staged_archive, args.checkpoint)
            else:
                result = verify(args.staging, args.checkpoint,
                                checkpoint_archive)
        elif args.command == 'build':
            result = build(args.output, args.package)
        else:
            result = rollback_plan(args.checkpoint, checkpoint_archive, repo)
    except PreflightError as error:
        print(json.dumps({'ok': False, 'error': str(error)}, ensure_ascii=False))
        return error.code
    except source_checkpoint.CheckpointError as error:
        print(json.dumps({'ok': False, 'error': str(error)}, ensure_ascii=False))
        return error.code
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result.get('ok') else 2


if __name__ == '__main__':
    sys.exit(main())

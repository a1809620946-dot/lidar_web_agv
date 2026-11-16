"""Plan 50/54: identity of the software that is *actually* released/running.

Why a Git hash is not enough
---------------------------
Plan section 2 requires ``implementation_id`` to describe the deployed runtime
source, including uncommitted work, and to be distinct from the configuration
hash.  The repository carries many dirty files on purpose (see AGENTS.md: HEAD
is not the baseline), so ``git rev-parse HEAD`` would name a tree nobody runs.
An ``implementation_id`` is therefore a digest over the *files a Python process
imports*, and it changes the moment one of them changes.

Plan 54 G1/G2
-------------
The previous identity was a hard-coded list of 34 files.  The acceptance review
proved that real dependencies (``teleop.py``, ``web_backend/lifecycle.py``,
``web_backend/security.py``, ``web/geometry.js``) were absent, so editing them
did not change the release identity.  That list is gone: the runtime inventory
is discovered from the package tree, with tests/docs/caches as the *only*
exclusions.  A file added to the package is part of the identity by default.

``implementation_manifest.json`` (written by
``scripts/generate-implementation-manifest.py``) records the id of a *release*
build.  Comparing it with the live digest is what tells an operator "the board
is running something that was never manifested" -- it never silently replaces
the live id with the manifested one.

Plan 54 also distinguishes two objects:

* the **runtime identity** (this module): the inner package files a running
  Python process imports plus the web assets it serves;
* the **release inventory** (``release_inventory``): every file the deploy
  archive really contains -- both ROS packages, install metadata, launch files,
  templates -- because "the package that was verified" and "the package that is
  uploaded" must be the same object.
"""

import hashlib
import json
import os
from pathlib import Path

SCHEMA = 's100.implementation/1'
RELEASE_SCHEMA = 's100.release-manifest/2'
ID_PREFIX = 'impl-'

#: Only tests, caches, docs and build by-products are excluded.  Everything
#: else is a release file by default -- an allow-list was exactly the plan-54
#: defect (a new dependency silently fell outside the identity).
EXCLUDED_DIRS = frozenset((
    '__pycache__', '.pytest_cache', '.pytest_tmp', '.git', 'test', 'work',
))
EXCLUDED_DIR_PREFIXES = ('.pytest-tmp', '.pytest_tmp')
EXCLUDED_SUFFIXES = ('.pyc', '.pyo')
RELEASE_PACKAGES = ('simple_follower_ros2', 'wheeltec_robot_nav2')
PACKAGE_RELATIVE = 'simple_follower_ros2/simple_follower_ros2'

#: Install metadata and configuration templates are outside the inner package,
#: so they are not part of the import identity.  They *are* part of the release
#: inventory and deployment-preflight verifies their exact fixed set, paths,
#: existence, hash and size inside the staged tree/archive (plan 54 G2).
INSTALL_METADATA = (
    'simple_follower_ros2/setup.py',
    'simple_follower_ros2/setup.cfg',
    'simple_follower_ros2/package.xml',
    'simple_follower_ros2/parameters/line_stop_v2.template.json',
    'simple_follower_ros2/parameters/ordinary_stop_v1.template.json',
)
MANIFEST_NAME = 'implementation_manifest.json'
RELEASE_MANIFEST_NAME = 'release_manifest.json'

#: Minimal bootstrapping guard.  The declared manifest is the authoritative
#: complete listing; this set stops ``write_manifest`` from blessing a tree
#: that lost an entry point or a core control dependency before the manifest
#: was ever generated.
CORE_REQUIRED_FILES = (
    '__init__.py',
    'station_demo.py',
    'station_test.py',
    'station_web.py',
    'teleop.py',
    'path_guidance.py',
    'line_capture_pilot.py',
    'ordinary_arrival.py',
    'navigation_controller.py',
    'navigation_pilot.py',
    'waypoint_pilot.py',
    'topology.py',
    'data_store.py',
    'motion_trace.py',
    'motion_supervisor.py',
    'localization_health.py',
    'implementation_id.py',
    'visual_tf.py',
    'imu_bias.py',
    'imu_bias_filter.py',
    'docking_runtime.py',
    'dock_mission.py',
    'docking_controller.py',
    'docking_geometry.py',
    'predock.py',
    'web_backend/app.py',
    'web_backend/site_service.py',
    'web_backend/commands.py',
    'web_backend/state.py',
    'web_backend/control.py',
    'web_backend/lifecycle.py',
    'web_backend/security.py',
    'web_backend/docking_api.py',
    'web_backend/streams.py',
    'web_backend/pose_gate.py',
    'web/app.js',
    'web/index.html',
    'web/geometry.js',
    'web/workbench.js',
    'web/docking.js',
    'web/docking.css',
)

_CACHE = {}


def package_dir():
    return Path(__file__).resolve().parent


def release_root():
    """Directory that contains the two ROS packages (``board/`` in the repo)."""

    return package_dir().parents[1]


def repo_root():
    """Repository root (kept for callers that need ``scripts/``)."""

    return package_dir().parents[2]


def package_relative():
    """``simple_follower_ros2/simple_follower_ros2`` relative to the release root."""

    return PACKAGE_RELATIVE


def _is_excluded(relative):
    parts = Path(relative).parts
    if any(part in EXCLUDED_DIRS for part in parts):
        return True
    if any(part.startswith(prefix)
           for part in parts for prefix in EXCLUDED_DIR_PREFIXES):
        return True
    name = parts[-1] if parts else ''
    if name.startswith('.'):
        return True
    if '.bak.' in name:
        return True
    if Path(name).suffix.lower() in EXCLUDED_SUFFIXES:
        return True
    if Path(name).suffix.lower() in ('.md',):
        return True
    return False


def is_excluded(relative):
    """Return whether a path is outside the deployable release inventory."""

    return _is_excluded(relative)


def _discover(base):
    """Every identity file present under ``base`` (tests/docs/caches excluded)."""

    base = Path(base)
    names = []
    for path in sorted(base.rglob('*')):
        if not path.is_file():
            continue
        relative = path.relative_to(base).as_posix()
        if relative == MANIFEST_NAME:
            continue
        if _is_excluded(relative):
            continue
        names.append(relative)
    return tuple(names)


def _split_runtime(names):
    runtime, web = [], []
    for name in names:
        if name.startswith(('web/', 'web_backend/')):
            web.append(name)
        else:
            runtime.append(name)
    return tuple(runtime), tuple(web)


#: Discovered once at import; refreshed explicitly through ``refresh_inventory``
#: in long-lived tools.  A running controller imports a frozen tree anyway.
RUNTIME_FILES, WEB_BACKEND_FILES = _split_runtime(_discover(package_dir()))


def refresh_inventory(root=None):
    """Re-discover the module-level lists (used by ``--check``/preflight)."""

    global RUNTIME_FILES, WEB_BACKEND_FILES
    base = package_dir() if root is None else Path(root)
    RUNTIME_FILES, WEB_BACKEND_FILES = _split_runtime(_discover(base))
    _CACHE.clear()
    return RUNTIME_FILES, WEB_BACKEND_FILES


def release_inventory(root=None):
    """``(relative_path, absolute_path)`` for every file the release contains.

    ``root`` is the directory that contains ``simple_follower_ros2`` and
    ``wheeltec_robot_nav2`` (the repository ``board/`` directory, or the root of
    an extracted archive/staging tree).
    """

    base = Path(root) if root is not None else release_root()
    entries = []
    for package in RELEASE_PACKAGES:
        directory = base / package
        if not directory.is_dir():
            continue
        for path in sorted(directory.rglob('*')):
            if not path.is_file():
                continue
            relative = path.relative_to(base).as_posix()
            if _is_excluded(relative):
                continue
            entries.append((relative, path))
    entries.sort(key=lambda item: item[0])
    return entries


def release_files(root=None):
    return tuple(name for name, _path in release_inventory(root))


def install_metadata_paths(root=None):
    base = Path(root) if root is not None else release_root()
    return tuple((name, base / name) for name in INSTALL_METADATA)


def missing_install_metadata(root=None):
    return [name for name, path in install_metadata_paths(root)
            if not path.is_file()]


def required_paths(root=None):
    """``(relative_path, absolute_path)`` for every actual runtime file."""

    base = Path(root) if root is not None else package_dir()
    return [(name, base / name) for name in _discover(base)]


def runtime_paths(root=None):
    """Absolute paths of the runtime files that exist under ``root``.

    Kept for callers that only want what is present (staging copies).  Identity
    and release checks use :func:`missing_files`/the release manifest, which is
    the part plan 54 requires: a required file that is absent must be *reported*,
    not skipped.
    """

    return [path for _name, path in required_paths(root)]


def expected_paths(root=None):
    """Paths the declared manifest says must exist.

    Before the first manifest exists the discovered tree is the expectation (a
    bootstrap release cannot compare against a record it has not written yet).
    After that, a deleted dependency stays in the expectation and is reported
    missing instead of silently shrinking the package.
    """

    base = Path(root) if root is not None else package_dir()
    declared = load_declared(base)
    recorded = (declared or {}).get('files') or ()
    names = [item.get('path') for item in recorded if item.get('path')]
    if names:
        return tuple(names)
    return _discover(base)


def missing_files(root=None):
    """Relative names of required runtime files that are absent."""

    base = Path(root) if root is not None else package_dir()
    present = set(_discover(base))
    missing = [name for name in expected_paths(base) if name not in present]
    if load_declared(base) is None:
        missing.extend(name for name in CORE_REQUIRED_FILES
                       if name not in present and name not in missing)
    return missing


def unexpected_files(root=None):
    """Files present in the tree but absent from the declared manifest."""

    base = Path(root) if root is not None else package_dir()
    declared = load_declared(base)
    if declared is None:
        return []
    recorded = {item.get('path') for item in declared.get('files', ())}
    return sorted(set(_discover(base)) - recorded)


def _digest_file(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 16), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _digest_entries(entries):
    digest = hashlib.sha256()
    for entry in entries:
        digest.update(entry['path'].encode('utf-8'))
        digest.update(b'\0')
        digest.update((entry['sha256'] or '-missing-').encode('ascii'))
        digest.update(b'\n')
    return digest.hexdigest()


def _entries_for(root, names):
    """Actual-file entries plus explicit ``missing`` markers for expected names."""

    base = Path(root)
    entries = []
    for name in names:
        path = base / name
        if not path.is_file():
            entries.append({'path': name, 'sha256': None, 'missing': True})
            continue
        try:
            entries.append({'path': name, 'sha256': _digest_file(path),
                            'bytes': path.stat().st_size})
        except OSError:
            entries.append({'path': name, 'sha256': None, 'missing': True})
    entries.sort(key=lambda item: item['path'])
    return entries


def source_listing(root=None):
    """``(listing, digest)`` of the runtime files, deterministic and sorted.

    A required file that is missing is *listed* with ``sha256: None`` and
    ``missing: True`` instead of being skipped: skipping made "deploy without the
    control node" produce the same id as a complete release (plan 52 R6).
    """

    base = Path(root) if root is not None else package_dir()
    present = set(_discover(base))
    names = sorted(present | set(expected_paths(base)))
    entries = _entries_for(base, names)
    return entries, _digest_entries(entries)


def compute_implementation_id(root=None):
    """``impl-<16 hex>`` from the live runtime sources.

    Deliberately **not** cached: the deployment preflight must recompute the id
    from the actual staged/archive bytes after a file changes, even when the
    process already computed the old value (plan 54 G2 reproduction 2).
    """

    _entries, digest = source_listing(root)
    return ID_PREFIX + digest[:16]


def implementation_id(root=None, refresh=False):
    """The process-wide identity; ``refresh`` re-reads the files."""

    key = str(Path(root).resolve()) if root is not None else '__live__'
    if refresh or key not in _CACHE:
        _CACHE[key] = compute_implementation_id(root)
    return _CACHE[key]


def refresh(root=None):
    return implementation_id(root, refresh=True)


def dirty_files(root=None):
    """Runtime files whose bytes differ from the declared release manifest.

    ``None`` means the manifest itself is missing: the honest answer is "no
    declared identity", not "everything is clean".
    """

    declared = load_declared(root)
    if declared is None:
        return None
    recorded = {item['path']: item.get('sha256')
                for item in declared.get('files', [])}
    base = Path(root) if root is not None else package_dir()
    present = set(_discover(base))
    names = sorted(present | set(recorded))
    entries = _entries_for(base, names)
    changed = []
    for entry in entries:
        if recorded.get(entry['path']) != entry['sha256']:
            changed.append(entry['path'])
    return changed


def load_declared(root=None):
    base = package_dir() if root is None else Path(root)
    path = base / MANIFEST_NAME
    if not path.is_file():
        return None
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        return None
    return data


def snapshot(root=None):
    """Everything the UI/evidence needs to describe the running software."""

    entries, digest = source_listing(root)
    declared = load_declared(root)
    current = compute_implementation_id(root)
    declared_id = (declared or {}).get('implementation_id')
    dirty = dirty_files(root)
    missing = [entry['path'] for entry in entries if entry.get('missing')]
    return {
        'schema': SCHEMA,
        'implementation_id': current,
        'source_digest': digest,
        'declared_implementation_id': declared_id,
        'declared_match': (None if declared_id is None
                           else declared_id == current),
        'declared_built_at': (declared or {}).get('built_at'),
        'declared_files': len((declared or {}).get('files', ())) or None,
        'dirty_files': dirty,
        'dirty': (None if dirty is None else bool(dirty)),
        'missing_files': missing,
        'complete': not missing,
        'files': entries,
        'root': str(Path(root).resolve()) if root is not None else str(
            package_dir()),
        'reproducible': False,
        'note': ('digest of the runtime sources actually present; uncommitted '
                 'edits are part of the identity on purpose'),
    }


def matches(expected, root=None):
    """True only when ``expected`` names exactly the running sources."""

    if not isinstance(expected, str) or not expected.strip():
        return False
    return expected.strip() == compute_implementation_id(root)


def write_manifest(path=None, root=None, built_at=None):
    """Write the release manifest used by the deploy/preflight tools.

    Refuses to write a manifest for a tree that lost one of
    :data:`CORE_REQUIRED_FILES`.  The manifest is generated from the files that
    are actually present, so it can never omit a dependency that exists; it can
    only be regenerated after an intentional file removal.
    """

    import datetime

    base = package_dir() if root is None else Path(root)
    present = set(_discover(base))
    missing_core = [name for name in CORE_REQUIRED_FILES
                    if name not in present]
    if missing_core:
        raise RuntimeError(
            '发布清单不能包含缺失的必需运行文件: ' + ', '.join(missing_core))
    entries = _entries_for(base, sorted(present))
    digest = _digest_entries(entries)
    payload = {
        'schema': SCHEMA,
        'built_at': built_at or datetime.datetime.now().astimezone().isoformat(
            timespec='seconds'),
        'implementation_id': ID_PREFIX + digest[:16],
        'source_digest': digest,
        'files': entries,
        'git': _git_identity(),
        'note': ('generated from the runtime sources themselves; this manifest '
                 'is excluded from its own digest'),
    }
    target = Path(path) if path is not None else base / MANIFEST_NAME
    temporary = target.with_name(target.name + '.tmp')
    temporary.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')
    os.replace(temporary, target)
    _CACHE.clear()
    return payload


def release_manifest(root=None, implementation_id_value=None, built_at=None):
    """The complete release listing for a staged tree or extracted archive.

    ``files`` covers **every** file in the release (both ROS packages, web
    assets, launch files, install metadata and templates).  The runtime
    ``implementation_id`` is recomputed from the inner package bytes unless the
    caller already did so.
    """

    import datetime

    base = Path(root) if root is not None else release_root()
    entries = _entries_for(base, [name for name, _path in release_inventory(base)])
    package = base / PACKAGE_RELATIVE
    if not package.is_dir():
        raise RuntimeError(f'发布树缺少控制包目录: {package}')
    current = (implementation_id_value
               or compute_implementation_id(package))
    install = []
    for name in INSTALL_METADATA:
        path = base / name
        install.append({
            'path': name,
            'bytes': path.stat().st_size if path.is_file() else None,
            'sha256': _digest_file(path) if path.is_file() else None,
            'present': path.is_file(),
        })
    payload = {
        'schema': RELEASE_SCHEMA,
        'built_at': built_at or datetime.datetime.now().astimezone().isoformat(
            timespec='seconds'),
        'implementation_id': current,
        'source_digest': _digest_entries(
            _entries_for(package, _discover(package))),
        'package_root': PACKAGE_RELATIVE,
        'release_root': '.',
        'files': entries,
        'install_metadata': install,
        'missing_install_metadata': [item['path'] for item in install
                                     if not item['present']],
        'excluded': {
            'dirs': sorted(EXCLUDED_DIRS),
            'dir_prefixes': list(EXCLUDED_DIR_PREFIXES),
            'suffixes': list(EXCLUDED_SUFFIXES) + ['.md'],
            'names': ['*.bak.*', '.*', MANIFEST_NAME],
        },
        'note': ('complete release listing; the runtime identity is the digest '
                 'of the inner package, install metadata is verified separately'),
    }
    return payload


def write_release_manifest(target, payload):
    target = Path(target)
    temporary = target.with_name(target.name + '.tmp')
    temporary.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')
    os.replace(temporary, target)
    return payload


def _git_identity():
    import subprocess

    result = {}
    for key, args in (('head', ['rev-parse', 'HEAD']),
                      ('branch', ['rev-parse', '--abbrev-ref', 'HEAD'])):
        try:
            completed = subprocess.run(
                ['git', '-C', str(release_root())] + args,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
        except OSError:
            return {'available': False}
        if completed.returncode == 0:
            result[key] = completed.stdout.decode(
                'utf-8', 'replace').strip()
    result['available'] = bool(result)
    return result

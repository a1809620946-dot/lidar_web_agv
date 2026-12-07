"""No-image ROS bag packaging, lossless compression and bounded retention.

This module is ROS-free. The separate, opt-in voyage_recorder process owns
rosbag2; no control callback compresses data or deletes files. Native CDR
messages and metadata remain replayable after extracting the tar archive.
"""
from __future__ import annotations

import ctypes
import ctypes.util
import hashlib
import io
import json
from pathlib import Path
import shutil
import tarfile
import time

SCHEMA = 's100.voyage/1'
ROOT_MARKER = '.s100-voyage-root'
MAX_SEGMENT_BYTES = 128 << 20
DEFAULT_QUOTA = 2 << 30
DEFAULT_MIN_FREE = 6 << 30
TOPICS = (
    '/scan', '/imu/data_raw', '/imu/data_ekf', '/odom', '/odom_combined',
    '/tf', '/tf_static', '/amcl_pose', '/initialpose', '/cmd_vel',
    '/imu/bias_ready', '/motion/imu_policy', '/imu_bias/policy_ack',
    '/imu_bias/diagnostics', '/diagnostics', '/parameter_events', '/map',
)
REQUIRED_TOPICS = ('/scan', '/imu/data_raw', '/imu/data_ekf', '/odom',
                   '/odom_combined', '/tf')
CONTROL_TOPIC = '/s100/voyage/controller'
RECEIPT_TOPIC = '/s100/voyage/receipts'


def json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, separators=(',', ':'))+'\n').encode('utf-8')


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def file_sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def write_json(path, value):
    path = Path(path)
    tmp = path.with_name(path.name+'.tmp')
    tmp.write_bytes(json_bytes(value))
    tmp.replace(path)


def zstd(data, *, decompress=False, level=1):
    """One bounded zstd frame: stdlib on 3.14, libzstd on ROS Humble/Python 3.10."""
    try:
        from compression import zstd as codec
    except ImportError:
        codec = None
    if codec is not None:
        if decompress:
            size = codec.get_frame_info(data).decompressed_size
            if size is not None and size > MAX_SEGMENT_BYTES:
                raise ValueError('oversized zstd frame')
            decoder = codec.ZstdDecompressor()
            result = decoder.decompress(data, max_length=MAX_SEGMENT_BYTES+1)
            if len(result) > MAX_SEGMENT_BYTES or not decoder.eof or decoder.unused_data:
                raise ValueError('oversized, truncated or trailing zstd frame')
        else:
            if len(data) > MAX_SEGMENT_BYTES:
                raise ValueError('segment exceeds compression memory bound')
            result = codec.compress(data, level=level)
        return result
    libname = ctypes.util.find_library('zstd')
    if not libname:
        raise RuntimeError('libzstd is required; compression is never silently disabled')
    lib = ctypes.CDLL(libname)
    size_t = ctypes.c_size_t
    lib.ZSTD_isError.argtypes = [size_t]
    lib.ZSTD_isError.restype = ctypes.c_uint
    src = ctypes.create_string_buffer(data)
    if decompress:
        lib.ZSTD_getFrameContentSize.argtypes = [ctypes.c_void_p, size_t]
        lib.ZSTD_getFrameContentSize.restype = ctypes.c_ulonglong
        bound = lib.ZSTD_getFrameContentSize(src, len(data))
        if bound == (1 << 64)-1:
            # rosbag2's streaming file compressor may omit the content size.
            # Decode in bounded blocks instead of allocating by the frame header.
            class InBuffer(ctypes.Structure):
                _fields_ = [('src', ctypes.c_void_p), ('size', size_t), ('pos', size_t)]
            class OutBuffer(ctypes.Structure):
                _fields_ = [('dst', ctypes.c_void_p), ('size', size_t), ('pos', size_t)]
            lib.ZSTD_createDStream.restype = ctypes.c_void_p
            lib.ZSTD_initDStream.argtypes = [ctypes.c_void_p]
            lib.ZSTD_initDStream.restype = size_t
            lib.ZSTD_freeDStream.argtypes = [ctypes.c_void_p]
            lib.ZSTD_decompressStream.argtypes = [ctypes.c_void_p, ctypes.POINTER(OutBuffer), ctypes.POINTER(InBuffer)]
            lib.ZSTD_decompressStream.restype = size_t
            stream = lib.ZSTD_createDStream()
            if not stream:
                raise MemoryError('zstd decoder allocation failed')
            pieces, total, remaining = [], 0, 1
            inp = InBuffer(ctypes.cast(src, ctypes.c_void_p), len(data), 0)
            try:
                if lib.ZSTD_isError(lib.ZSTD_initDStream(stream)):
                    raise ValueError('zstd decoder initialization failed')
                while inp.pos < inp.size:
                    block = ctypes.create_string_buffer(1 << 16)
                    output = OutBuffer(ctypes.cast(block, ctypes.c_void_p), len(block), 0)
                    old_pos = inp.pos
                    remaining = lib.ZSTD_decompressStream(stream, ctypes.byref(output), ctypes.byref(inp))
                    if lib.ZSTD_isError(remaining):
                        raise ValueError('zstd decompression failed')
                    total += output.pos
                    if total > MAX_SEGMENT_BYTES:
                        raise ValueError('oversized zstd frame')
                    pieces.append(block.raw[:output.pos])
                    if remaining == 0:
                        if inp.pos != inp.size:
                            raise ValueError('trailing zstd data')
                        return b''.join(pieces)
                    if old_pos == inp.pos and output.pos == 0:
                        raise ValueError('zstd decoder made no progress')
                raise ValueError('truncated zstd frame')
            finally:
                lib.ZSTD_freeDStream(stream)
        if bound > MAX_SEGMENT_BYTES:
            raise ValueError('invalid or oversized zstd frame')
        func = lib.ZSTD_decompress
        func.argtypes = [ctypes.c_void_p, size_t, ctypes.c_void_p, size_t]
        args = ()
    else:
        if len(data) > MAX_SEGMENT_BYTES:
            raise ValueError('segment exceeds compression memory bound')
        lib.ZSTD_compressBound.argtypes = [size_t]
        lib.ZSTD_compressBound.restype = size_t
        bound = lib.ZSTD_compressBound(len(data))
        func = lib.ZSTD_compress
        func.argtypes = [ctypes.c_void_p, size_t, ctypes.c_void_p, size_t, ctypes.c_int]
        args = (int(level),)
    dest = ctypes.create_string_buffer(max(1, bound))
    func.restype = size_t
    count = func(dest, bound, src, len(data), *args)
    if lib.ZSTD_isError(count):
        raise ValueError('zstd compression/decompression failed')
    return dest.raw[:count]


def assert_no_images(topic_rows):
    for row in topic_rows:
        meta = row.get('topic_metadata', row)
        name, typ = meta.get('name', ''), meta.get('type', '')
        if (typ.endswith(('/Image', '/CompressedImage'))
                or any(x in name.lower() for x in ('image', 'camera', 'video', 'jpeg'))):
            raise ValueError(f'image/camera topic forbidden: {name}')


def read_bag_metadata(directory):
    import yaml
    directory = Path(directory).resolve()
    data = yaml.safe_load((directory/'metadata.yaml').read_text(encoding='utf-8'))
    info = data['rosbag2_bagfile_information']
    assert_no_images(info.get('topics_with_message_count', []))
    if info['storage_identifier'] != 'sqlite3':
        raise ValueError('prototype expects standard sqlite3 ROS bags')
    return data, info


def child_file(directory, relative):
    directory = Path(directory).resolve()
    path = directory/relative
    if path.is_symlink() or not path.resolve().is_relative_to(directory):
        raise ValueError('unsafe bag member path')
    if not path.is_file():
        raise ValueError(f'missing bag member: {relative}')
    return path


def pack_bag(source, destination, *, context=None, level=1):
    """Produce a new tar with native .db3.zstd files; never alter the source.

    The context MUST distinguish historical partial evidence, simulated
    sensors and a live full recording. Compression ratios alone prove neither
    topic delivery nor historical sensor coverage.
    """
    started = time.perf_counter()
    source, destination = Path(source).resolve(), Path(destination)
    if destination.exists():
        raise FileExistsError(destination)
    data, info = read_bag_metadata(source)
    counts = {r['topic_metadata']['name']: r['message_count']
              for r in info.get('topics_with_message_count', [])}
    missing = [t for t in REQUIRED_TOPICS if not counts.get(t)]
    # Humble serializes CompressionMode as FILE, while other rosbag writers
    # use file. Both denote file compression; message compression stays out.
    already = (info.get('compression_format') == 'zstd'
               and str(info.get('compression_mode', '')).casefold() == 'file')
    if info.get('compression_format') and not already:
        raise ValueError('unsupported existing compression')
    # Validate all paths and byte budgets before creating an output archive.
    sources = [(name, child_file(source, name)) for name in info['relative_file_paths']]
    if not sources:
        raise ValueError('empty bag')
    if any(p.stat().st_size > MAX_SEGMENT_BYTES for _, p in sources):
        raise ValueError('bag segment exceeds prototype memory bound')
    manifest = dict(context or {})
    manifest.update(schema=SCHEMA, no_images=True, compression='zstd',
                    compression_level=None if already else level,
                    topic_counts=counts, missing_required_topics=missing,
                    original_segment_bytes=0, compressed_segment_bytes=0, segments=[])
    manifest['evidence_incomplete'] = bool(missing or manifest.get('evidence_incomplete'))
    tmp = destination.with_name(destination.name+'.partial')
    if tmp.exists():
        raise FileExistsError(tmp)
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        with tarfile.open(tmp, 'w') as tar:
            def add(name, payload):
                member = tarfile.TarInfo(name)
                member.size = len(payload)
                tar.addfile(member, io.BytesIO(payload))
            new_paths = []
            for name, path in sources:
                raw = path.read_bytes()
                if already:
                    compressed, raw = raw, zstd(raw, decompress=True)
                    new = Path(name).name
                else:
                    compressed = zstd(raw, level=level)
                    new = Path(name).name+'.zstd'
                    if zstd(compressed, decompress=True) != raw:
                        raise ValueError('lossless round-trip failed')
                manifest['original_segment_bytes'] += len(raw)
                manifest['compressed_segment_bytes'] += len(compressed)
                manifest['segments'].append(dict(path='bag/'+new, raw_bytes=len(raw),
                    raw_sha256=sha256(raw), compressed_bytes=len(compressed),
                    compressed_sha256=sha256(compressed)))
                new_paths.append(new)
                add('bag/'+new, compressed)
            old_paths = info['relative_file_paths']
            mapping = dict(zip(old_paths, new_paths))
            if already:
                # Humble's files[].path can retain the pre-compression .db3
                # name although relative_file_paths points at .db3.zstd.
                for old, new in zip(old_paths, new_paths):
                    if old.endswith('.zstd'):
                        mapping.setdefault(old[:-len('.zstd')], new)
            info.update(relative_file_paths=new_paths, compression_format='zstd', compression_mode='file')
            for f in info.get('files', []):
                if f['path'] not in mapping:
                    raise ValueError('bag file index references an unknown segment')
                f['path'] = mapping[f['path']]
            # JSON is valid YAML; ROS bag metadata has no Python-specific tags.
            metadata = json_bytes(data)
            manifest['metadata_sha256'] = sha256(metadata)
            add('bag/metadata.yaml', metadata)
            add('manifest.json', json_bytes(manifest))
        # Never publish a final name before independent archive verification.
        verify_archive(tmp)
        tmp.replace(destination)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    return dict(archive=str(destination), archive_bytes=destination.stat().st_size,
                archive_sha256=file_sha256(destination), elapsed_seconds=time.perf_counter()-started,
                **manifest)


def verify_archive(path):
    with tarfile.open(path, 'r') as tar:
        members = tar.getmembers()
        names = [m.name for m in members]
        if len(set(names)) != len(names) or any(not m.isfile() for m in members):
            raise ValueError('unexpected archive member')
        manifest = json.load(tar.extractfile('manifest.json'))
        if manifest.get('schema') != SCHEMA or not manifest.get('no_images'):
            raise ValueError('wrong voyage archive schema')
        expected = {'manifest.json', 'bag/metadata.yaml'} | {s['path'] for s in manifest['segments']}
        if set(names) != expected:
            raise ValueError('archive member mismatch')
        metadata = tar.extractfile('bag/metadata.yaml').read()
        if sha256(metadata) != manifest['metadata_sha256']:
            raise ValueError('metadata checksum mismatch')
        info = json.loads(metadata)['rosbag2_bagfile_information']
        assert_no_images(info.get('topics_with_message_count', []))
        if {'bag/'+p for p in info['relative_file_paths']} != expected-{'manifest.json', 'bag/metadata.yaml'}:
            raise ValueError('bag file paths mismatch')
        for segment in manifest['segments']:
            name = segment['path']
            if not name.startswith('bag/') or '/' in name[4:] or not name.endswith('.db3.zstd'):
                raise ValueError('unsafe archive path')
            member = tar.getmember(name)
            if member.size > MAX_SEGMENT_BYTES + (1 << 20):
                raise ValueError('oversized archive member')
            compressed = tar.extractfile(member).read()
            if sha256(compressed) != segment['compressed_sha256']:
                raise ValueError('compressed checksum mismatch')
            raw = zstd(compressed, decompress=True)
            if len(raw) != segment['raw_bytes'] or sha256(raw) != segment['raw_sha256']:
                raise ValueError('uncompressed checksum mismatch')
    return manifest


def managed_root(root):
    root = Path(root)
    if root.is_symlink():
        raise ValueError('managed root must not be a symlink')
    root = root.resolve()
    marker = root/ROOT_MARKER
    if root.exists() and not marker.exists() and any(root.iterdir()):
        raise ValueError('refuse to manage an existing unrelated directory')
    root.mkdir(parents=True, exist_ok=True)
    if marker.exists() and marker.read_text(encoding='utf-8') != SCHEMA:
        raise ValueError('wrong managed root marker')
    marker.write_text(SCHEMA, encoding='utf-8')
    return root


def tree_bytes(root):
    return sum(p.stat().st_size for p in Path(root).rglob('*') if p.is_file() and not p.is_symlink())


def storage_ready(root, *, quota=DEFAULT_QUOTA, min_free=DEFAULT_MIN_FREE, reserve=64 << 20):
    root = Path(root)
    used = tree_bytes(root)
    free = shutil.disk_usage(root).free
    return dict(ready=used+reserve <= quota and free-reserve >= min_free,
                used_bytes=used, free_bytes=free, reserve_bytes=reserve,
                quota_bytes=quota, min_free_bytes=min_free)


def cleanup_plan(root, *, now=None, quota=DEFAULT_QUOTA, success_age=48*3600,
                 failure_age=7*24*3600, free_bytes=None, min_free=DEFAULT_MIN_FREE):
    """Plan only: preserve active/unknown data, failures and their prior 3 successes.

    Protected evidence requires a verified export receipt before it becomes
    eligible. Bytes and free-space limits take priority over age, never over
    evidence protection. If only protected data remains, report blocked.
    """
    root = Path(root).resolve()
    if (root/ROOT_MARKER).read_text(encoding='utf-8') != SCHEMA:
        raise ValueError('not a voyage root')
    now = time.time() if now is None else now
    total = tree_bytes(root)
    free = shutil.disk_usage(root).free if free_bytes is None else free_bytes
    rows = []
    for p in root.iterdir():
        if p.is_symlink() or not p.is_dir():
            continue
        try:
            if any(c.is_symlink() for c in p.rglob('*')):
                continue
            meta = json.loads((p/'session.json').read_text(encoding='utf-8'))
            if (meta.get('schema') != SCHEMA or meta.get('status') != 'closed'
                    or (p/'.active').exists()):
                continue
            archive = p/'voyage.tar'
            receipt = json.loads((p/'export_verified.json').read_text()) if (p/'export_verified.json').is_file() else {}
            exported = (bool(receipt.get('archive_sha256')) and archive.is_file()
                        and file_sha256(archive) == receipt['archive_sha256'])
            rows.append(dict(path=p, meta=meta, exported=exported, bytes=tree_bytes(p)))
        except (OSError, ValueError, KeyError):
            continue
    rows.sort(key=lambda r: r['meta'].get('finished_wall', now))
    protected = set()
    for i, row in enumerate(rows):
        if row['meta'].get('outcome') != 'SUCCEEDED' or row['meta'].get('evidence_incomplete'):
            if not row['exported']:
                protected.add(row['path'])
                group = row['meta'].get('test_group_id')
                predecessors = [r for r in rows[:i] if r['meta'].get('outcome') == 'SUCCEEDED'
                                and r['meta'].get('test_group_id') == group]
                protected.update(r['path'] for r in predecessors[-3:])
    candidates = []
    for row in rows:
        if row['path'] in protected:
            continue
        age = now-row['meta'].get('finished_wall', now)
        limit = success_age if row['meta'].get('outcome') == 'SUCCEEDED' else failure_age
        pressure = total > quota or free < min_free
        if age < limit and not pressure:
            continue
        candidates.append(dict(directory=str(row['path']), bytes=row['bytes']))
        total -= row['bytes']; free += row['bytes']
    return dict(candidates=candidates, protected=[str(p) for p in sorted(protected)],
                projected_bytes=total, projected_free_bytes=free,
                blocked=total > quota or free < min_free,
                policy=dict(quota=quota, min_free=min_free,
                            success_age=success_age, failure_age=failure_age))


def apply_cleanup(root, plan):
    """Explicit caller opt-in; revalidate eligibility immediately before each removal."""
    root = Path(root).resolve()
    fresh = cleanup_plan(root, **plan.get('policy', {}))
    eligible = {x['directory'] for x in fresh['candidates']}
    removed = []
    for row in plan['candidates']:
        p = Path(row['directory'])
        if (str(p) not in eligible or p.is_symlink() or p.parent.resolve() != root
                or (p/'.active').exists()):
            continue
        # Only verified closed, direct children of this dedicated root.
        shutil.rmtree(p)
        removed.append(str(p))
    return removed

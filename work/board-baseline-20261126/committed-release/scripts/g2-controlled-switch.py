#!/usr/bin/env python3
"""Plan 112 formal G2: controlled switch for the S100 board.

Why this exists
---------------
``deploy-to-board.ps1 -WebOnly`` extracts a package into the live source tree
without restarting ``station-web``.  On this board the running process imports
the package through ``build/simple_follower_ros2`` -> symlink -> ``src``, so a
restart is required to load new code; extracting without one leaves the disk
tree and the loaded modules on different revisions.  It also means the unit
must be restarted, not just overwritten.

The board user cannot stop/start ``station-web.service`` non-interactively
(``sudo -n`` needs a password and there is no polkit rule).  The unit is
``Restart=always``, so this tool performs an equivalent controlled restart:
SIGTERM the station_web child (clean shutdown), let systemd restart the unit,
then verify the new process.

Subcommands (run in order)
--------------------------
  check     local manifest + verified release archive + read-only board state
  backup    remote source tar + consistent state.db backup + config copies
  stage     upload archive, verify hash, extract to staging, verify identity
  switch    hot-replace src, SIGTERM restart, formal-G2 post checks
  rollback  restore the backup source tree, SIGTERM restart, verify rollback
  finalize  after a rollback drill: re-apply the candidate and verify
  status    read-only observation

The tool writes only: scratch files under %TEMP% on the PC, the staging /
backup directories on the board, and copies of evidence under
``--evidence``.  It never publishes a velocity, never starts NAV and never
touches the mission database except through the read-only verify script.
"""

import argparse
import base64
import hashlib
import json
import os
import queue
import re
import shlex
import signal
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

SERVICE = 'station-web.service'
REMOTE_SRC = '/home/wheeltec/wheeltec_ros2/src'
REMOTE_PKG = REMOTE_SRC + '/simple_follower_ros2'
REMOTE_DB = '/home/wheeltec/s100_data/state.db'
REMOTE_VERIFY = 'verify-formal-g2.py'
REMOTE_LOCK = '/tmp/s100-source-deployment.lock'
REMOTE_ACTIVITY = REMOTE_LOCK + '.activity'
REMOTE_OWNER = REMOTE_LOCK + '.owner'


class LocalDeploymentLock:
    """One OS-backed lock per board, shared by all stamps and deploy modes."""
    def __init__(self, host, user):
        identity = hashlib.sha256((user + '@' + host).encode()).hexdigest()[:20]
        self.path = Path(tempfile.gettempdir()) / ('s100-deploy-' + identity + '.lock')

    def __enter__(self):
        self.handle = open(self.path, 'a+b')
        self.handle.seek(0)
        if self.handle.read(1) == b'':
            self.handle.write(b'0')
            self.handle.flush()
        self.handle.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(self.handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            self.handle.close()
            raise RuntimeError('another deployment holds local lock: %s' % self.path) from error
        return self

    def __exit__(self, *_):
        self.handle.close()


def run_child(command, cwd, timeout=600):
    """Stop the complete local process tree before waiting for remote quiescence."""
    process = subprocess.Popen(command, cwd=str(cwd), stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, text=True,
                               encoding='utf-8', errors='replace',
                               start_new_session=os.name != 'nt')
    try:
        stdout, stderr = process.communicate(timeout=timeout)
    except BaseException:
        if os.name == 'nt':
            subprocess.run(['taskkill', '/PID', str(process.pid), '/T', '/F'],
                           capture_output=True, timeout=20)
        else:
            os.killpg(process.pid, signal.SIGKILL)
        process.communicate(timeout=30)
        raise
    return subprocess.CompletedProcess(command, process.returncode, stdout, stderr)


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def run_encoded_remote_command(args):
    """Run one UTF-8/base64 encoded remote command without PowerShell quoting."""
    try:
        payload = base64.b64decode(args.encoded_command, validate=True)
        command = payload.decode('utf-8')
    except (ValueError, UnicodeDecodeError) as error:
        raise RuntimeError('invalid UTF-8 command payload') from error
    if not command or '\x00' in command:
        raise RuntimeError('empty or NUL-containing remote command')
    board = Board(args.host, args.user, args.key)
    try:
        completed = subprocess.run(
            board.ssh_arguments() + [command],
            capture_output=True, text=True, encoding='utf-8',
            errors='replace', timeout=args.timeout)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError('remote command timed out after %ss' % args.timeout) from error
    sys.stdout.write(completed.stdout)
    sys.stderr.write(completed.stderr)
    return completed.returncode


class Board:
    def __init__(self, host, user, key, timeout=60):
        self.host = host
        self.user = user
        self.key = key
        self.timeout = timeout
        self.token = None
        self.lease_process = None

    def ssh_arguments(self):
        return ['ssh', '-T', '-i', self.key, '-o', 'BatchMode=yes',
                '-o', 'ConnectTimeout=6', '-o', 'ServerAliveInterval=10',
                '-o', 'ServerAliveCountMax=2', '%s@%s' % (self.user, self.host)]

    @contextmanager
    def lease(self):
        """Keep flock alive; on disconnect wait until every guarded job exits."""
        token = uuid.uuid4().hex
        cleanup = ('flock -x 8; [ "$(cat %s 2>/dev/null)" != %s ] || rm -f %s'
                   % (REMOTE_OWNER, token, REMOTE_OWNER))
        command = ('exec 9>%s; flock -n 9 || exit 73; exec 8>%s; '
                   'trap %s EXIT; printf %%s %s >%s; '
                   'printf "LOCKED %s\\n"; cat >/dev/null'
                   % (REMOTE_LOCK, REMOTE_ACTIVITY, shlex.quote(cleanup),
                      token, REMOTE_OWNER, token))
        process = subprocess.Popen(self.ssh_arguments() + [command],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, text=True,
                                   encoding='utf-8', errors='replace')
        lines = queue.Queue()
        threading.Thread(target=lambda: lines.put(process.stdout.readline()),
                         daemon=True).start()
        try:
            try:
                line = lines.get(timeout=15)
            except queue.Empty as error:
                raise RuntimeError('board deployment lock handshake timed out') from error
            if line.strip() != 'LOCKED ' + token:
                raise RuntimeError('board deployment lock refused: %r' % line)
            self.token, self.lease_process = token, process
            yield token
        finally:
            self.token, self.lease_process = None, None
            if process.stdin:
                process.stdin.close()
                process.stdin = None
            try:
                process.communicate(timeout=150)
            except subprocess.TimeoutExpired:
                # The remote cleanup still owns the global lock while waiting
                # for jobs. Never remove the lock or owner file from the PC.
                process.kill()
                process.communicate(timeout=10)

    def guarded(self, command, exclusive=False, wait=120):
        if not self.token or not self.lease_process or self.lease_process.poll() is not None:
            raise RuntimeError('no live board deployment lease; mutation refused')
        body = '[ "$(cat %s 2>/dev/null)" = %s ] || exit 74; %s' % (
            REMOTE_OWNER, shlex.quote(self.token), command)
        return 'flock %s -w %d %s sh -c %s' % (
            '-x' if exclusive else '-s', wait, REMOTE_ACTIVITY, shlex.quote(body))

    def quiesce(self):
        # The exclusive activity lock cannot be acquired while an old tar,
        # child SSH, verification or restart command is still running.
        completed = self.ssh('true', timeout=150, exclusive=True)
        if completed.returncode != 0:
            raise RuntimeError('remote jobs did not quiesce; recovery refused: %s'
                               % completed.stderr[-2000:])

    def ssh(self, command, timeout=None, exclusive=False):
        command = self.guarded(command, exclusive=exclusive)
        completed = subprocess.run(
            self.ssh_arguments() + [command],
            capture_output=True, text=True, encoding='utf-8',
            errors='replace',
            timeout=timeout or self.timeout)
        return completed

    def check(self, command, timeout=None):
        completed = self.ssh(command, timeout=timeout)
        if completed.returncode != 0:
            raise RuntimeError(
                'remote command failed (%s): %s\n%s' % (
                    completed.returncode, command, completed.stderr[-2000:]))
        return completed.stdout

    def scp(self, local, remote):
        completed = subprocess.run(
            ['scp', '-q', '-i', self.key, '-o', 'BatchMode=yes',
             str(local), '%s@%s:%s' % (self.user, self.host, remote)],
            capture_output=True, text=True, encoding='utf-8',
            errors='replace', timeout=self.timeout)
        if completed.returncode != 0:
            raise RuntimeError('scp failed: %s -> %s\n%s'
                               % (local, remote, completed.stderr[-2000:]))

    def scp_down(self, remote, local):
        Path(local).parent.mkdir(parents=True, exist_ok=True)
        completed = subprocess.run(
            ['scp', '-q', '-i', self.key, '-o', 'BatchMode=yes',
             '%s@%s:%s' % (self.user, self.host, remote), str(local)],
            capture_output=True, text=True, encoding='utf-8',
            errors='replace', timeout=self.timeout)
        if completed.returncode != 0:
            raise RuntimeError('scp down failed: %s -> %s\n%s'
                               % (remote, local, completed.stderr[-2000:]))

    def wait_restart(self, old_pid, timeout=150):
        deadline = time.monotonic() + timeout
        last = {}
        while time.monotonic() < deadline:
            time.sleep(1.0)
            raw = self.check(
                "systemctl show %s -p MainPID -p ActiveState -p NRestarts"
                % SERVICE, timeout=min(10, max(1, deadline - time.monotonic())))
            last = dict(line.split('=', 1) for line in raw.splitlines()
                        if '=' in line)
            if (last.get('ActiveState') == 'active'
                    and last.get('MainPID') not in ('0', '', old_pid)):
                health = self.ssh(
                    'curl -sf -o /dev/null --max-time 2 '
                    'http://127.0.0.1:8088/api/v1/health')
                if health.returncode == 0:
                    return last
        raise RuntimeError('service did not restart within %ss: %r'
                           % (timeout, last))


class Tool:
    def __init__(self, args):
        self.args = args
        self.board = Board(args.host, args.user, args.key)
        self.repo = Path(args.repo).resolve()
        self.stamp = args.stamp
        self.run_dir = Path(tempfile.gettempdir()) / ('g2-switch-' + self.stamp)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.state_path = self.run_dir / 'state.json'
        self.evidence = Path(args.evidence).resolve()
        self.evidence.mkdir(parents=True, exist_ok=True)
        self.state = self.load_state()

    # -- state -----------------------------------------------------------
    def load_state(self):
        if self.state_path.is_file():
            state = json.loads(self.state_path.read_text(encoding='utf-8'))
            if (self.args.candidate_id is not None
                    and self.args.candidate_id != state.get('candidate_id')):
                raise RuntimeError('candidate id differs from saved switch state; '
                                   'use a new --stamp for a new candidate')
            if not re.fullmatch(r'impl-[0-9a-f]{16}',
                                state.get('candidate_id', '')):
                raise RuntimeError('saved switch state has no valid candidate id')
            return state
        if self.args.candidate_id is None:
            raise RuntimeError('--candidate-id is required for a new switch state')
        return {
            'stamp': self.stamp,
            'stage': '/home/wheeltec/s100-staging/g2-' + self.stamp,
            'backup': '/home/wheeltec/s100-backups/g2-' + self.stamp,
            'candidate_id': self.args.candidate_id,
            'archive': '',
            'archive_sha': '',
            'manifest_sha': '',
        }

    def save_state(self):
        temporary = self.state_path.with_name('state-' + uuid.uuid4().hex + '.tmp')
        with open(temporary, 'w', encoding='utf-8') as handle:
            json.dump(self.state, handle, ensure_ascii=False, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, self.state_path)

    def phase(self, name, **facts):
        self.state['phase'] = name
        self.state['phase_epoch'] = time.time()
        self.state.update(facts)
        self.save_state()

    def record(self, name, payload):
        path = self.evidence / ('%s-%s.json' % (self.stamp, name))
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                        encoding='utf-8')
        return path

    # -- local -----------------------------------------------------------
    def check_local_identity(self):
        manifest_script = self.repo / 'scripts' / 'generate-implementation-manifest.py'
        completed = subprocess.run(
            [sys.executable, str(manifest_script), '--check'],
            capture_output=True, text=True, encoding='utf-8',
            errors='replace', cwd=str(self.repo))
        if completed.returncode != 0:
            raise RuntimeError('candidate manifest check failed: %s\n%s'
                               % (completed.stdout, completed.stderr))
        manifest = json.loads(completed.stdout.strip().splitlines()[-1])
        if manifest.get('implementation_id') != self.state['candidate_id']:
            raise RuntimeError('candidate id mismatch: %r' % manifest)
        self.state['manifest_sha'] = sha256_file(
            self.repo / 'board' / 'simple_follower_ros2'
            / 'simple_follower_ros2' / 'implementation_manifest.json')

    def local_check(self):
        self.check_local_identity()
        archive = self.args.archive
        if not archive:
            archive = str(Path(tempfile.gettempdir())
                          / ('g2-candidate-build-%s.tar.gz' % self.stamp))
            preflight = self.repo / 'scripts' / 'deployment-preflight.py'
            completed = subprocess.run(
                [sys.executable, str(preflight), 'build',
                 '--output', archive, '--package', 'simple_follower_ros2'],
                capture_output=True, text=True, encoding='utf-8',
                errors='replace', cwd=str(self.repo))
            if completed.returncode != 0:
                raise RuntimeError('deployment-preflight build failed: %s\n%s'
                                   % (completed.stdout, completed.stderr))
            build = json.loads(completed.stdout[completed.stdout.index('{'):])
            if build.get('ok') is not True:
                raise RuntimeError('preflight build not ok: %r' % build)
            if build.get('staged_recomputed_implementation_id') != \
                    self.state['candidate_id']:
                raise RuntimeError('archive identity mismatch: %r' % build)
        self.verify_archive(archive)
        self.state['archive'] = str(Path(archive).resolve())
        self.state['archive_sha'] = sha256_file(archive)
        # The release archive is verified locally, but the extraction root checks
        # below are the authority for the live tree.
        self.save_state()
        print('local candidate ok: id=%s archive_sha=%s manifest_sha=%s' % (
            self.state['candidate_id'], self.state['archive_sha'],
            self.state['manifest_sha']))

    def verify_archive(self, archive):
        completed = subprocess.run(
            [sys.executable, str(self.repo / 'scripts' / 'deployment-preflight.py'),
             'verify', '--archive', str(archive)], capture_output=True, text=True,
            encoding='utf-8', errors='replace', cwd=str(self.repo), timeout=180)
        if completed.returncode != 0:
            raise RuntimeError('release archive verification failed: %s\n%s'
                               % (completed.stdout[-4000:], completed.stderr[-2000:]))
        result = json.loads(completed.stdout)
        if not result.get('ok') or result.get('staged_recomputed_implementation_id') != self.state['candidate_id']:
            raise RuntimeError('verified archive candidate mismatch: %r' % result)
        with tarfile.open(archive, 'r:gz') as handle:
            names = []
            for member in handle.getmembers():
                path = Path(member.name)
                if path.is_absolute() or '..' in path.parts or '\\' in member.name:
                    raise RuntimeError('unsafe archive member: ' + member.name)
                if not (member.isfile() or member.isdir()):
                    raise RuntimeError('release archive links are not supported')
                if member.isfile():
                    if member.name == 'release_manifest.json':
                        continue
                    if not member.name.startswith('simple_follower_ros2/'):
                        raise RuntimeError('G2 accepts only the simple_follower_ros2 package')
                    names.append(member.name)
        self.state['release_files'] = names

    # -- remote read-only verify ----------------------------------------
    def ensure_remote_verify(self):
        source = self.repo / 'scripts' / REMOTE_VERIFY
        remote = self.state['stage'] + '/' + REMOTE_VERIFY
        self.board.check('mkdir -p %s' % self.state['stage'])
        self.board.scp(source, remote)

    def remote_verify(self, phase, out_name, extra=''):
        run_id = uuid.uuid4().hex
        remote_out = '%s/%s-%s.json' % (self.state['stage'], out_name, run_id)
        command = ('cd %s && python3 %s --phase %s --out %s %s'
                   % (self.state['stage'], REMOTE_VERIFY, phase,
                      remote_out, extra))
        completed = self.board.ssh(command, timeout=240)
        # Do not download or interpret an output file when the remote
        # verifier itself failed to execute.  The path is run-id unique, but
        # accepting a stale/partial file after SSH failure would still turn a
        # transport error into false deployment evidence.
        if completed.returncode not in (0, 1):
            raise RuntimeError(
                'verification execution failed (%s): %s'
                % (completed.returncode, completed.stderr[-2000:]))
        # A failed run may still write useful failure evidence, but it must
        # never be accepted as a successful or stale result.
        local = self.run_dir / (out_name + '-' + run_id + '.json')
        self.board.scp_down(remote_out, local)
        try:
            payload = json.loads(local.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError) as error:
            raise RuntimeError('verify output unreadable (%s): %s\n%s'
                               % (error, completed.stdout[-2000:],
                                  completed.stderr[-2000:]))
        self.record(out_name, payload)
        if completed.returncode != 0 and payload.get('ok') is True:
            raise RuntimeError('verification exited %s despite ok result: %s'
                               % (completed.returncode, completed.stderr[-2000:]))
        if completed.returncode not in (0, 1):
            raise RuntimeError('verification execution failed (%s): %s'
                               % (completed.returncode, completed.stderr[-2000:]))
        payload['_execution'] = {'run_id': run_id, 'returncode': completed.returncode}
        return payload

    def observe(self, name, extra=''):
        payload = self.remote_verify('observe', name, extra)
        ids = {
            'in_process': (payload.get('http', {}).get('capabilities') or {})
            .get('implementation_id'),
            'disk': (payload.get('disk') or {}).get('implementation_id'),
            'declared': (payload.get('disk') or {}).get(
                'declared_implementation_id'),
            'main_pid': (payload.get('service') or {}).get('MainPID'),
            'state': (payload.get('http', {}).get('status') or {}).get('state'),
            'db_user_version': (payload.get('db') or {}).get('user_version'),
        }
        print('observe %s: %r' % (name, ids))
        return payload, ids

    # -- subcommands -----------------------------------------------------
    def cmd_check(self):
        self.local_check()
        self.ensure_remote_verify()
        payload, ids = self.observe('check-pre')
        failures = payload.get('checks', {}).get('failures') or []
        if failures:
            raise RuntimeError('board pre-check failed: %r' % failures)
        self.state['pre'] = ids
        self.phase('checked')
        print('check ok; pre-state recorded')

    def cmd_backup(self):
        backup = self.state['backup']
        if self.state.get('backup_facts'):
            print('retaining immutable backup: %s' % backup)
            return
        self.board.check('mkdir -p %s' % backup)
        self.board.check(
            "test ! -e %s/source.tar.gz && tar -czf %s/source.tar.gz -C %s simple_follower_ros2 && sha256sum %s/source.tar.gz > %s/source.sha256"
            % (backup, backup, REMOTE_SRC, backup, backup), timeout=300)
        inventory = """import json, pathlib, sys
sys.path.insert(0, %r)
from simple_follower_ros2 import implementation_id
names = [name for name, path in implementation_id.release_inventory(pathlib.Path(%r))
         if name.startswith('simple_follower_ros2/')]
assert names, 'empty original release inventory'
pathlib.Path(%r).write_text(json.dumps(names), encoding='utf-8')
""" % (REMOTE_PKG, REMOTE_SRC, backup + '/rollback-files.json')
        self.board.check('python3 -c ' + shlex.quote(inventory))
        self.board.check('if test -f %s/release_manifest.json; then cp -p %s/release_manifest.json %s/release_manifest.json; fi'
                         % (REMOTE_SRC, REMOTE_SRC, backup))
        self.board.check(
            "sqlite3 %s \".backup '%s/state.db'\"" % (REMOTE_DB, backup),
            timeout=120)
        self.board.check(
            "cp -p /home/wheeltec/s100_data/docking_debug.json "
            "/home/wheeltec/s100_data/ordinary_stop_v2.json %s/ || true"
            % backup)
        facts = self.board.check(
            "sha256sum %s/source.tar.gz %s/state.db; "
            "python3 -c \"import sqlite3;c=sqlite3.connect('%s/state.db');"
            "print('backup_user_version',c.execute('PRAGMA user_version')"
            ".fetchone()[0]);print('backup_integrity',c.execute('PRAGMA "
            "integrity_check').fetchone()[0])\"" % (backup, backup, backup))
        self.state['backup_facts'] = facts.strip().splitlines()
        self.phase('backed-up')
        print('backup created at %s\n%s' % (backup, facts))

    def cmd_stage(self):
        archive = self.state['archive']
        remote_archive = self.state['stage'] + '/candidate.tar.gz'
        self.board.check('mkdir -p %s' % self.state['stage'])
        self.board.scp(archive, remote_archive)
        remote_sha = self.board.check(
            "sha256sum %s | cut -d' ' -f1" % remote_archive).strip()
        if remote_sha != self.state['archive_sha']:
            raise RuntimeError('remote archive hash mismatch: %r != %r'
                               % (remote_sha, self.state['archive_sha']))
        self.board.check(
            'rm -rf %s/extract && mkdir -p %s/extract && '
            'tar -xzf %s -C %s/extract'
            % (self.state['stage'], self.state['stage'], remote_archive,
               self.state['stage']))
        probe = self.board.check(
            "cd %s/extract/simple_follower_ros2 && PYTHONPATH=$PWD python3 -c "
            "\"from simple_follower_ros2 import implementation_id as i;"
            "print('staged_id',i.compute_implementation_id());"
            "print('staged_manifest',i.load_declared()['implementation_id'])\""
            % self.state['stage'])
        if ('staged_id ' + self.state['candidate_id']) not in probe:
            raise RuntimeError('staged identity mismatch:\n%s' % probe)
        self.state['remote_archive'] = remote_archive
        self.state['stage_probe'] = probe.strip().splitlines()
        self.phase('staged')
        print('stage ok: %s\n%s' % (remote_archive, probe))

    def restart(self):
        raw = self.board.check(
            "systemctl show %s -p MainPID -p Restart" % SERVICE)
        props = dict(line.split('=', 1) for line in raw.splitlines()
                     if '=' in line)
        if props.get('Restart') != 'always':
            raise RuntimeError('unit Restart is not always: %r' % props)
        old_pid = props.get('MainPID', '')
        if old_pid in ('', '0'):
            raise RuntimeError('no MainPID to restart')
        epoch = int(time.time()) - 1
        self.board.check(
            "MAIN=%s; CHILD=$(pgrep -P $MAIN | head -1); "
            "[ -n \"$CHILD\" ] || CHILD=$MAIN; kill -TERM $CHILD"
            % old_pid)
        new = self.board.wait_restart(old_pid)
        print('restart ok: %s -> %s' % (old_pid, new.get('MainPID')))
        return epoch, old_pid, new.get('MainPID')

    def cmd_switch(self):
        backup = self.state['backup']
        if not self.state.get('backup_facts'):
            self.cmd_backup()
        payload, ids = self.observe('switch-pre')
        failures = payload.get('checks', {}).get('failures') or []
        if failures:
            raise RuntimeError('switch pre-check failed: %r' % failures)
        self.state['pre'] = ids
        self.phase('switch-prechecked')
        self.check_local_identity()
        archive = self.state.get('archive')
        if not archive or sha256_file(archive) != self.state.get('archive_sha'):
            raise RuntimeError('saved verified release archive is missing or changed')
        self.verify_archive(archive)
        self.phase('switch-starting')
        try:
            completed = run_child([
                'powershell.exe', '-NoProfile', '-NonInteractive',
                '-ExecutionPolicy', 'Bypass', '-File',
                str(self.repo / 'scripts' / 'deploy-to-board.ps1'),
                '-BoardHost', self.args.host, '-BoardUser', self.args.user,
                '-KeyPath', self.args.key, '-PythonExecutable', sys.executable,
                '-WebOnly', '-AllowActiveService',
                '-DeploymentToken', self.board.token,
                '-VerifiedArchive', archive,
                '-ExpectedArchiveSha', self.state['archive_sha'],
                '-ExpectedImplementationId', self.state['candidate_id'],
            ], self.repo, timeout=600)
            if completed.returncode != 0:
                raise RuntimeError('standard deployment failed: %s\n%s'
                                   % (completed.stdout[-4000:],
                                      completed.stderr[-4000:]))
            print(completed.stdout)
            self.phase('switch-copied')
            disk = self.remote_verify(
                'disk', 'switch-disk', '--expected-id %s' % self.state['candidate_id'])
            if not disk.get('ok'):
                raise RuntimeError('disk check failed: %r' % disk.get('checks'))
            self.phase('switch-restarting')
            epoch, old_pid, new_pid = self.restart()
            self.phase('switch-verifying', restart_epoch=epoch,
                       old_pid=old_pid, new_pid=new_pid)
            post = self.remote_verify(
                'post', 'switch-post', '--expected-id %s --since-epoch %d --bench'
                % (self.state['candidate_id'], epoch))
            if not post.get('ok'):
                raise RuntimeError('post check failed: %r' % post.get('checks'))
            self.phase('switched', switch={
                'epoch': epoch, 'old_pid': old_pid, 'new_pid': new_pid,
                'post': post.get('checks')})
        except BaseException as error:
            self.phase('recovery-pending', switch_error=repr(error))
            try:
                # Never race a timed-out SSH/tar. If its activity lock remains
                # held or our lease was lost, stop and require manual recovery.
                self.board.quiesce()
                self.rollback('switch-exception')
            except BaseException as recovery_error:
                self.phase('recovery-required', recovery_error=repr(recovery_error))
                raise RuntimeError('switch failed and safe recovery was not completed; '
                                   'do not retry blindly: %r; recovery: %r'
                                   % (error, recovery_error)) from error
            raise
        print('switch ok: new_pid=%s in_process_id=%s'
              % (new_pid, post['http']['capabilities'].get(
                  'implementation_id')))

    def rollback(self, reason):
        backup = self.state['backup']
        print('ROLLBACK (%s): restoring %s/source.tar.gz' % (reason, backup))
        try:
            self.board.quiesce()
            self.phase('rollback-restoring', rollback_reason=reason)
            self.board.check('sha256sum -c %s/source.sha256' % backup)
            script = """import json, pathlib, tarfile, shutil
root = pathlib.Path(%r)
backup = pathlib.Path(%r)
candidate = json.loads(%r)
original = set(json.loads((backup / 'rollback-files.json').read_text()))
with tarfile.open(backup / 'source.tar.gz', 'r:gz') as archive:
    members = {m.name: m for m in archive.getmembers() if m.isfile()}
    for name in sorted(original | set(candidate)):
        path = pathlib.PurePosixPath(name)
        if path.is_absolute() or '..' in path.parts or not name.startswith('simple_follower_ros2/'):
            raise RuntimeError('unsafe rollback file: ' + name)
        target = root / name
        if name in members:
            target.parent.mkdir(parents=True, exist_ok=True)
            if target.is_symlink():
                raise RuntimeError('rollback target is a symlink: ' + name)
            with archive.extractfile(members[name]) as source, open(target, 'wb') as dest:
                shutil.copyfileobj(source, dest)
        elif name in candidate:
            if target.is_symlink() or target.is_file():
                target.unlink()
    for cache in (root / 'simple_follower_ros2').rglob('__pycache__'):
        if cache.is_dir() and not cache.is_symlink():
            shutil.rmtree(cache)
manifest = root / 'release_manifest.json'
if (backup / 'release_manifest.json').is_file():
    shutil.copy2(backup / 'release_manifest.json', manifest)
elif manifest.is_file():
    manifest.unlink()
""" % (REMOTE_SRC, backup, json.dumps(self.state.get('release_files', [])))
            self.board.check('python3 -c ' + shlex.quote(script), timeout=150)
            self.phase('rollback-restarting')
            epoch, old_pid, new_pid = self.restart()
            check = self.remote_verify(
                'rollback', 'rollback-verify',
                '--expected-disk-id %s' % self.state.get(
                    'pre', {}).get('disk', ''))
            self.state['rollback'] = {
                'reason': reason, 'epoch': epoch, 'old_pid': old_pid,
                'new_pid': new_pid, 'ok': check.get('ok'),
            }
            self.phase('rolled-back' if check.get('ok') else 'recovery-required')
            print('rollback result: %r' % check.get('checks'))
            if not check.get('ok'):
                raise RuntimeError('rollback verification failed: %r'
                                   % check.get('checks'))
        except Exception as error:  # noqa: BLE001
            print('ROLLBACK FAILED: %r' % error)
            raise

    def cmd_rollback(self):
        self.rollback('manual')
        print('rollback ok')

    def cmd_finalize(self):
        self.cmd_switch()
        print('final state is the candidate')

    def cmd_status(self):
        self.observe('status')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=(
        'check', 'backup', 'stage', 'switch', 'rollback', 'finalize',
        'status', 'standard', 'remote-command'))
    parser.add_argument('--host', default='192.168.100.1')
    parser.add_argument('--user', default='wheeltec')
    parser.add_argument('--key', default=str(
        Path.home() / '.ssh' / 's100_agv_ed25519'))
    parser.add_argument('--repo', default=str(
        Path(__file__).resolve().parents[1]))
    parser.add_argument('--archive', default=None)
    parser.add_argument('--archive-sha', default=None)
    parser.add_argument('--encoded-command', default=None)
    parser.add_argument('--timeout', type=int, default=180)
    parser.add_argument('--web-only', action='store_true')
    parser.add_argument('--io-only', action='store_true')
    parser.add_argument('--build', action='store_true')
    parser.add_argument('--allow-active-service', action='store_true')
    parser.add_argument('--candidate-id', default=None,
                        help='expected impl-<16 lowercase hex> identity; required '
                             'for a new --stamp and frozen in its saved state')
    parser.add_argument('--evidence', default=str(
        Path(__file__).resolve().parents[1] / '..' / 'lidar_web' / 'docs'
        / '2026-11-14' / '115_evidence'))
    parser.add_argument('--stamp', default=time.strftime('%Y%m%d_%H%M%S'))
    args = parser.parse_args(argv)
    if args.command == 'remote-command':
        if not args.encoded_command:
            parser.error('--encoded-command is required for remote-command')
        if args.timeout not in range(1, 1801):
            parser.error('--timeout must be between 1 and 1800 seconds')
        return run_encoded_remote_command(args)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', args.stamp):
        parser.error('--stamp must contain only 1-80 letters, digits, _ or -')
    if (args.candidate_id is not None
            and not re.fullmatch(r'impl-[0-9a-f]{16}', args.candidate_id)):
        parser.error('--candidate-id must be impl-<16 lowercase hex>')
    with LocalDeploymentLock(args.host, args.user):
        if args.command == 'standard':
            board = Board(args.host, args.user, args.key)
            with board.lease():
                command = ['powershell.exe', '-NoProfile', '-NonInteractive',
                           '-ExecutionPolicy', 'Bypass', '-File',
                           str(Path(args.repo) / 'scripts' / 'deploy-to-board.ps1'),
                           '-BoardHost', args.host, '-BoardUser', args.user,
                           '-KeyPath', args.key, '-PythonExecutable', sys.executable,
                           '-DeploymentToken', board.token]
                for enabled, flag in ((args.web_only, '-WebOnly'),
                                      (args.io_only, '-IoOnly'),
                                      (args.build, '-Build'),
                                      (args.allow_active_service, '-AllowActiveService')):
                    if enabled:
                        command.append(flag)
                for value, flag in ((args.archive, '-VerifiedArchive'),
                                    (args.archive_sha, '-ExpectedArchiveSha'),
                                    (args.candidate_id, '-ExpectedImplementationId')):
                    if value:
                        command.extend([flag, value])
                try:
                    result = run_child(command, args.repo)
                except BaseException:
                    board.quiesce()
                    raise
                print(result.stdout)
                print(result.stderr, file=sys.stderr)
                return result.returncode
        tool = Tool(args)
        with tool.board.lease():
            getattr(tool, 'cmd_' + args.command)()
    return 0


if __name__ == '__main__':
    sys.exit(main())

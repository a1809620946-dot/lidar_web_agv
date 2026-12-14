import hashlib
import io
import json
import os
import re
import sqlite3
import subprocess
import sys
import tarfile
from pathlib import Path
from urllib.request import urlopen

import yaml


def service_package(service):
    command = subprocess.check_output(
        ['systemctl', 'show', service, '-p', 'ExecStart', '--value'], text=True)
    match = re.search(r'PYTHONPATH="(/opt/s100/releases/[\w.-]+):', command)
    if not match:
        raise RuntimeError(f'Cannot locate active overlay for {service}')
    return Path(match.group(1)) / 'simple_follower_ros2'


def live_identity():
    with urlopen('http://127.0.0.1:8088/api/v1/capabilities', timeout=5) as response:
        return json.load(response)['implementation_id']


stage = Path(sys.argv[1]).resolve()
stage.mkdir(mode=0o700, parents=True, exist_ok=True)
active = service_package('station-web.service')
observer = service_package('s100-return-observer.service')
nav = Path('/opt/s100/releases/impl-9198df038916d98d.6yb0Xz')
brake = Path('/opt/s100/releases/return-brake-20261128.zJgh9s')
vendor = Path('/home/wheeltec/wheeltec_ros2/install')
site = Path('/home/wheeltec/s100_data')
manifest = json.loads((active/'implementation_manifest.json').read_text())
assert live_identity() == manifest['implementation_id']
files = {}
def add(p, dest=None):
    p = Path(p)
    if not p.is_file():
        raise ValueError(str(p))
    target = Path(dest or p)
    assert target.is_absolute() and '..' not in target.parts
    files[str(target).lstrip('/')] = p
def tree(folder):
    if not folder.is_dir():
        raise FileNotFoundError(folder)
    for parent, dirs, names in os.walk(folder, followlinks=True):
        dirs[:] = [d for d in dirs if d not in {'__pycache__', '.pytest_cache', '.git'}]
        for name in names:
            if '.bak' in name or name.endswith(('.pyc', '~', '.log')): continue
            p = Path(parent)/name
            if p.is_file(): add(p)
for row in manifest['files']:
    file = active/row['path']
    assert hashlib.sha256(file.read_bytes()).hexdigest() == row['sha256'], file
    add(file)
add(active/'implementation_manifest.json')
tree(observer)
for base in [nav/'install', brake/'install', brake/'src/simple_follower_ros2', Path('/opt/s100/releases/mapping-wheel-odom-20261130')]:
    tree(base)
for name in ['simple_follower_ros2','share','simple_follower_ros2.egg-info','prefix_override']:
    tree(brake/'build/simple_follower_ros2'/name)
for p in ['/etc/s100/project-overlay.bash','/usr/local/lib/s100/startup-clock.py','/usr/local/sbin/s100-web-set-time','/etc/sudoers.d/s100-module-control','/etc/sudoers.d/s100-web-time-sync','/etc/sudoers.d/s100-return-monitor']:
    add(p)
units=Path('/etc/systemd/system')
for p in [units/'station-web.service',*units.glob('s100-*.service')]:
    add(p)
    for conf in (units/(p.name+'.d')).glob('*.conf'):
        add(conf)
rules=Path('/etc/udev/rules.d')
for p in list(rules.glob('wheeltec_*.rules'))+[rules/x for x in ['56-orbbec-usb.rules','camera.rules','60-persistent-v4l.rules','99-gpio.rules']]: add(p)
for name in ['turn_on_wheeltec_robot','astra_camera','astra_camera_msgs','lslidar_driver','lslidar_msgs','nav2_amcl','nav2_map_server','nav2_lifecycle_manager','aruco','aruco_msgs','aruco_ros']:
    tree(vendor/name)
add(vendor.parent/'build/aruco_ros/single')
tree(vendor.parent/'src/aruco_ros-humble-devel')
tree(vendor/'wheeltec_robot_urdf/share/wheeltec_robot_urdf/urdf')
# Keep matching calibration source for future vendor workspace rebuilds.
for p in list(files.values()):
    if p.is_relative_to(vendor) and p.resolve().is_relative_to(vendor.parent/'src') and p.suffix in {'.yaml','.xml','.py','.urdf','.xacro'}: add(p.resolve())
# Keep the private snapshot separate from the empty mission queues on a new board.
with sqlite3.connect('file:'+str(site/'state.db')+'?mode=ro',uri=True) as src:
    with sqlite3.connect(stage/'state.db') as snapshot:
        src.backup(snapshot)
db=sqlite3.connect(stage/'clean.db')
with sqlite3.connect((stage/'state.db').as_uri()+'?mode=ro',uri=True) as src:
    src.backup(db)
db.execute('pragma journal_mode=delete')
db.execute('pragma secure_delete=on')
for name in ['activities','events','missions']: db.execute('delete from '+name)
db.execute("delete from sqlite_sequence where name in ('activities','events','missions')")
db.commit()
db.execute('vacuum')
assert db.execute('pragma integrity_check').fetchone()==('ok',)
assert not db.execute('pragma foreign_key_check').fetchall()
for row in db.execute('select yaml_path,image_path from maps'):
    for path in row:
        assert Path(path).resolve().is_relative_to(site/'maps')
        add(path)
settings = {k: json.loads(v) for k,v in db.execute('select key,value from settings')}
map_id, revision = settings['active_map_id'], settings['active_map_revision']
identity = {
    'implementation_id': manifest['implementation_id'],
    'runtime_package': str(active),
    'map_id': map_id,
    'map_revision': revision,
    'graph_revision': settings[f'graph_revision:{map_id}:{revision}'],
    'return_monitor_enabled': not (site/'return-monitor.disabled').exists(),
}
if not identity['return_monitor_enabled']:
    add(site/'return-monitor.disabled')
print(identity)
db.close()
add(stage/'clean.db',site/'state.db')
add('/home/wheeltec/.ros/s100_conveyor_task.json')
for name in ['exports/active_map.yaml','docking_calibration.json','docking_debug.json','ordinary_stop_v1.json','ordinary_stop_v2.json']: add(site/name)
# Freeze the board's project-specific Python dependencies, including ARM shared libraries.
from importlib import metadata
for prefix, names in [
    (Path('/home/wheeltec/.local/lib/python3.10/site-packages'), {'aiohttp','aiohappyeyeballs','aiosignal','async-timeout','frozenlist','idna','multidict','propcache','typing-extensions','yarl'}),
    (Path('/usr/local/lib/python3.10/dist-packages'), {'numpy','opencv-python','pillow'}),
]:
    found = set()
    for dist in metadata.distributions(path=[str(prefix)]):
        name = dist.metadata['Name'].lower().replace('_','-')
        if name not in names: continue
        found.add(name)
        for rel in dist.files or []:
            path = Path(dist.locate_file(rel)).resolve()
            if path.is_relative_to(prefix) and path.is_file() and path.suffix != '.pyc' and path.name != 'direct_url.json':
                add(path)
    assert found == names, names - found
baseline={}
for proc in Path('/proc').glob('[0-9]*/cmdline'):
    try: args=proc.read_bytes().decode().split('\0')
    except (FileNotFoundError,ProcessLookupError,UnicodeError): continue
    key=Path(args[0]).name
    if key not in {'wheeltec_robot_node','lslidar_driver_node','astra_camera_node','ekf_node','amcl','robot_state_publisher'}: continue
    params={}
    for index,arg in enumerate(args):
        if arg=='--params-file':
            for node,data in yaml.load(Path(args[index+1]).read_text(),Loader=yaml.FullLoader).items():
                if isinstance(data,dict) and 'ros__parameters' in data:
                    params.setdefault(node,{}).update(data['ros__parameters'])
    baseline[key]=params
assert len(baseline)==6 and all(baseline.values()), baseline.keys()
(stage/'launch-parameters.json').write_text(json.dumps(baseline,ensure_ascii=False,indent=2))
with tarfile.open(stage/'rootfs.tar.gz','w:gz',compresslevel=3,dereference=True) as tar:
    sums={}
    for dest,p in sorted(files.items()):
        data=p.read_bytes()
        sums[dest]=hashlib.sha256(data).hexdigest()
        info=tarfile.TarInfo(dest)
        info.size=len(data)
        info.mode=p.stat().st_mode & 0o777
        if dest.endswith('/state.db'): info.mode=0o600
        tar.addfile(info,io.BytesIO(data))
(stage/'files.json').write_text(json.dumps(sums,indent=2,sort_keys=True))
assert live_identity() == identity['implementation_id']
assert sums['home/wheeltec/wheeltec_ros2/install/aruco_ros/lib/aruco_ros/single'] == sums['home/wheeltec/wheeltec_ros2/build/aruco_ros/single']
(stage/'baseline.json').write_text(json.dumps(identity,indent=2)+'\n')
print(len(sums), (stage/'rootfs.tar.gz').stat().st_size)

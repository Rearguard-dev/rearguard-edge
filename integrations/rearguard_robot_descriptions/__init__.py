"""Versioned, checksum-pinned embodiment packages shipped with the edge.

Profile synchronization selects immutable references. Fetching copies the
selected release package into the local data cache; no moving upstream URL or
source-checkout modification is used on the deployment machine.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET


def library_root():
    root = Path(__file__).resolve().parents[2]
    for name in ('robot-descriptions', 'robot_descriptions'):
        if (root/name/'catalog.json').is_file():
            return root/name
    raise ValueError('Robot-description library missing; run rearguard update')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def reference(robot, *, library=None):
    library = Path(library) if library is not None else library_root()
    return json.loads((library/'catalog.json').read_text())['robots'][robot]


def _child(root, name):
    if not isinstance(name, str) or not name or Path(name).is_absolute() or '..' in Path(name).parts:
        raise ValueError('Invalid robot-description asset path')
    path = root/name
    if path.is_symlink() or not path.resolve().is_relative_to(root.resolve()):
        raise ValueError('Robot-description asset escapes package')
    return path


def verify(root, expected):
    root = Path(root)
    manifest_path = _child(root, 'manifest.json')
    if sha(manifest_path) != expected['manifest_sha256']:
        raise ValueError('Robot-description manifest checksum differs from profile')
    manifest = json.loads(manifest_path.read_text())
    if manifest['schema_version'] != 1 or any(manifest[key] != expected[key] for key in ('robot', 'version')):
        raise ValueError('Robot-description package identity differs')
    names = set()
    for asset in manifest['files']:
        path = _child(root, asset['path'])
        if asset['path'] in names or path.stat().st_size != asset['size'] or sha(path) != asset['sha256']:
            raise ValueError('Robot-description asset checksum differs')
        names.add(asset['path'])
    for variant in manifest['variants'].values():
        if variant not in names:
            raise ValueError('Unlisted robot description')
        model = ET.parse(_child(root, variant)).getroot()
        joints = [joint.attrib['name'] for joint in model.findall('joint') if joint.attrib['type'] != 'fixed']
        if len(joints) != len(set(joints)) or set(joints) != set(manifest['joint_order']):
            raise ValueError('Robot-description joint convention differs')
        for mesh in model.iter('mesh'):
            if mesh.attrib['filename'] not in names:
                raise ValueError('Unlisted robot-description mesh')
    return manifest


_verified = {}


def fetch(robot, expected=None, *, library=None, cache=None):
    library = Path(library) if library is not None else library_root()
    selected = reference(robot, library=library) if expected is None else dict(expected)
    # Only an exact version in this release's trusted catalog is admitted.
    if selected != reference(robot, library=library):
        raise ValueError('Requested robot description is unavailable in this edge release; run rearguard update')
    data = Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share'))
    cache = Path(cache) if cache is not None else data/'rearguard/robot-descriptions'
    target = cache/robot/(selected['version']+'-'+selected['manifest_sha256'])
    source = library/robot/selected['version']
    if not target.exists():
        verify(source, selected)
        target.parent.mkdir(parents=True, exist_ok=True)
        temp = Path(tempfile.mkdtemp(prefix='.fetch-', dir=target.parent))
        try:
            shutil.copytree(source, temp/'package')
            verify(temp/'package', selected)
            try:(temp/'package').rename(target)
            except OSError:
                if not target.is_dir():raise
        finally:shutil.rmtree(temp)
    if target.is_symlink():
        raise ValueError('Robot-description cache cannot be a symlink')
    # Stat signatures avoid hashing meshes every driver refresh. Any change
    # forces full verification; first use always verifies every listed asset.
    signature = tuple((str(p.relative_to(target)),p.stat().st_size,p.stat().st_mtime_ns,p.stat().st_ctime_ns,p.is_symlink())
                      for p in sorted(target.rglob('*')) if p.is_file() or p.is_symlink())
    key = str(target)
    if key not in _verified or _verified[key][0] != signature:
        _verified[key] = (signature, verify(target, selected))
    manifest = _verified[key][1]
    variant = 'wrist_camera'
    urdf = target/manifest['variants'][variant]
    return {**selected, 'variant':variant, 'path':str(urdf), 'urdf_sha256':sha(urdf),
            'manifest_path':str(target/'manifest.json'), 'calibration_convention':manifest['calibration_convention'],
            'workspace_collision_checked':False, 'limitations':manifest['limitations']}

#!/usr/bin/env python3
"""Install packaged first-party adapters into recognized local robot runtimes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess


def install_so101(hardware, prefix, check=False):
    python = hardware / '.venv/bin/python'
    launcher = hardware / 'run_modal_policy.sh'
    if not python.is_file() or not launcher.is_file():
        return {'status': 'not_installed', 'hardware': str(hardware)}
    # This marker distinguishes our first-party launcher from a user program.
    original = launcher.read_text()
    legacy = 'exec python "${HERE}/modal_policy_node.py"'
    target = prefix / 'share/harness/integrations/so101'
    managed = 'exec python ' + shlex.quote(str(target / 'modal_policy_node.py'))
    if legacy not in original and managed not in original:
        return {'status': 'unsupported_launcher', 'hardware': str(hardware),
                'reason': 'Custom policy launcher preserved; adapter not attached.'}
    result = subprocess.run([str(python), '-c',
        'import sysconfig; print(sysconfig.get_paths()["purelib"])'],
        check=True, text=True, capture_output=True, timeout=15)
    site = Path(result.stdout.strip())
    # Never install a module override into system Python by accident.
    if not site.is_relative_to(hardware / '.venv') or not site.is_dir():
        raise RuntimeError('SO101 interpreter does not use its own virtualenv')
    pth = site / 'rearguard_so101.pth'
    contents = f'import sys; sys.path.insert(0, {str(target)!r})\n'
    if check:
        if not pth.is_file() or pth.read_text() != contents or managed not in original:
            raise RuntimeError('SO101 integration needs installation')
    else:
        backup = prefix / 'integration-backups' / hashlib.sha256(original.encode()).hexdigest()
        if legacy in original:
            backup.mkdir(parents=True, exist_ok=True)
            (backup / launcher.name).write_text(original)
            replacement = launcher.with_suffix('.rearguard.tmp')
            replacement.write_text(original.replace(legacy, managed, 1))
            replacement.chmod(launcher.stat().st_mode & 0o777)
            replacement.replace(launcher)
        temporary = pth.with_suffix('.tmp')
        temporary.write_text(contents)
        temporary.replace(pth)
    return {'status': 'installed', 'hardware': str(hardware),
            'python': str(python), 'restart_required': True,
            'driver_version': '0.2.0', 'hardware_armed': False}


def uninstall_so101(hardware, prefix):
    report_path = prefix / 'integration-installation.json'
    if not report_path.is_file():
        return
    report = json.loads(report_path.read_text())
    entry = next((item for item in report.get('installations', [])
                  if item.get('hardware') == str(hardware) and item.get('status') == 'installed'), None)
    if entry is None:
        return
    target = prefix / 'share/harness/integrations/so101'
    launcher = hardware / 'run_modal_policy.sh'
    managed = 'exec python ' + shlex.quote(str(target / 'modal_policy_node.py'))
    if launcher.is_file():
        contents = launcher.read_text()
        if managed in contents:
            launcher.write_text(contents.replace(managed, 'exec python "${HERE}/modal_policy_node.py"', 1))
    site_result = subprocess.run([entry['python'], '-c',
        'import sysconfig; print(sysconfig.get_paths()["purelib"])'],
        check=True, text=True, capture_output=True, timeout=15)
    site = Path(site_result.stdout.strip())
    if not site.is_relative_to(hardware / '.venv'):
        raise RuntimeError('Refusing to remove integration outside the hardware virtualenv')
    pth = site / 'rearguard_so101.pth'
    expected = f'import sys; sys.path.insert(0, {str(target)!r})\n'
    if pth.is_file() and pth.read_text() == expected:
        pth.unlink()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--prefix', type=Path, required=True)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--uninstall', action='store_true')
    args = parser.parse_args()
    prefix = args.prefix.expanduser().resolve()
    if args.uninstall:
        report = prefix / 'integration-installation.json'
        if report.is_file():
            for entry in json.loads(report.read_text()).get('installations', []):
                uninstall_so101(Path(entry['hardware']), prefix)
            report.unlink()
        return
    target = prefix / 'share/harness/integrations/so101'
    for relative in ['retry_so101_hardware/follower_node.py',
                     'retry_so101_hardware/recovery_action_server.py',
                     'retry_so101_hardware/recovery_trajectory.py',
                     'modal_policy_node.py', 'recovery_client.py']:
        if not (target / relative).is_file():
            raise RuntimeError(f'Release is missing SO101 integration: {relative}')
    candidates = [Path.home() / 'rearguard-main/robot/hardware/so101_ros2',
                  Path.cwd() / 'robot/hardware/so101_ros2']
    if os.environ.get('REARGUARD_SO101_HOME'):
        candidates.insert(0, Path(os.environ['REARGUARD_SO101_HOME']).expanduser())
    results = [install_so101(path, prefix, args.check)
               for path in sorted({p.resolve() for p in candidates})]
    report = {'schema_version': 1, 'packaged_adapters': ['so101'],
              'installations': results, 'enforcement_authorized': False}
    if not args.check:
        (prefix / 'integration-installation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()

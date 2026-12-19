#!/usr/bin/env python3
"""Install packaged first-party adapters into recognized local robot runtimes."""
import argparse
import json
import os
from pathlib import Path
import subprocess


def install_so101(hardware, prefix, check=False):
    python = hardware / '.venv/bin/python'
    if not python.is_file():
        return {'status': 'not_installed', 'hardware': str(hardware)}
    target = prefix / 'share/harness/integrations/so101'
    result = subprocess.run([str(python), '-c',
        'import sysconfig; print(sysconfig.get_paths()["purelib"])'],
        check=True, text=True, capture_output=True, timeout=15)
    site = Path(result.stdout.strip())
    # Never install a module override into system Python by accident.
    if not site.is_relative_to(hardware / '.venv') or not site.is_dir():
        raise RuntimeError('SO101 interpreter does not use its own virtualenv')
    pth = site / 'rearguard_so101.pth'
    contents = f'import sys; sys.path.insert(0, {str(prefix / "share/harness/python")!r}); sys.path.insert(0, {str(target)!r})\n'
    if check:
        if not pth.is_file() or pth.read_text() != contents:
            raise RuntimeError('SO101 integration needs installation')
    else:
        # Source checkouts are updated exclusively through git pull. Attach
        # release modules only through the ignored runtime virtualenv.
        temporary = pth.with_suffix('.tmp')
        temporary.write_text(contents)
        temporary.replace(pth)
    subprocess.run([str(python), '-P', '-c',
        'import importlib.util, pathlib; '
        'import rclpy, numpy, rosidl_runtime_py, yaml, rearguard_robot_descriptions; '
        'from controller_manager_msgs.srv import ListControllers, SwitchController; '
        'from moveit_msgs.srv import GetPlanningScene, GetStateValidity; '
        'from control_msgs.action import FollowJointTrajectory; '
        'from retry_so101_hardware import installed_recovery, workcell_provider, provisioning; '
        f'assert pathlib.Path(installed_recovery.__file__).resolve().parent == pathlib.Path({str(target / "retry_so101_hardware")!r}).resolve(), "driver override did not resolve to the installed release"'],
        check=True,text=True,capture_output=True,timeout=15)
    return {'status': 'installed', 'hardware': str(hardware),
            'python': str(python), 'restart_required': True,
            'driver_version': '0.4.0', 'hardware_armed': False,
            'recovery_binding': 'automatic_disarmed_provisioning_and_qualified_profile',
            'enforcement_watchdog': 'native_ros_observer_lease'}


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
    # Never restore/rewrite tracked source during uninstall either. A legacy
    # launcher edited by an older release must be reconciled via git.
    site_result = subprocess.run([entry['python'], '-c',
        'import sysconfig; print(sysconfig.get_paths()["purelib"])'],
        check=True, text=True, capture_output=True, timeout=15)
    site = Path(site_result.stdout.strip())
    if not site.is_relative_to(hardware / '.venv'):
        raise RuntimeError('Refusing to remove integration outside the hardware virtualenv')
    pth = site / 'rearguard_so101.pth'
    expected = f'import sys; sys.path.insert(0, {str(prefix / "share/harness/python")!r}); sys.path.insert(0, {str(target)!r})\n'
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
                     'retry_so101_hardware/installed_recovery.py',
                     'retry_so101_hardware/workcell_provider.py',
                     'retry_so101_hardware/workcell_state.py',
                     'retry_so101_hardware/planning_runtime.py',
                     'retry_so101_hardware/provisioning.py',
                     'retry_so101_hardware/bounded_workcell.py',
                     'managed-runtime.json',
                     'recovery_client.py']:
        if not (target / relative).is_file():
            raise RuntimeError(f'Release is missing SO101 integration: {relative}')
    candidates = [Path.home() / 'rearguard-main/deployco/hardware/so101_ros2',
                  Path.cwd() / 'deployco/hardware/so101_ros2',
                  Path.home() / 'rearguard-main/robot/hardware/so101_ros2',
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

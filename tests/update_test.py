"""Exercise the installed updater with the original installer and mocked downloads.

No network, ROS install, real service, home directory or credentials are touched.
"""
import errno
import hashlib
import json
import os
import pty
import re
import select
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest

CLI, INSTALLER = map(Path, sys.argv[1:3])
sys.argv = [sys.argv[0]]
with tempfile.TemporaryDirectory(prefix='rearguard-version-test-') as state:
    CURRENT = subprocess.check_output([str(CLI), '--version'], text=True,
        env={**os.environ, 'REARGUARD_STATE_DIR': state}).strip().split()[-1]


def executable(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content)
    path.chmod(0o755)


class UpdateTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='rearguard update test ')
        self.root = Path(self.tmp.name)
        self.prefix = self.root / 'custom installation'
        (self.prefix / 'bin').mkdir(parents=True)
        shutil.copy2(CLI, self.prefix / 'bin/rearguard')
        target = self.prefix / 'share/harness/install/install.sh'
        target.parent.mkdir(parents=True)
        shutil.copy2(INSTALLER, target)
        self.home = self.root / 'home'
        self.home.mkdir()
        self.state = self.root / 'state'
        self.state.mkdir()
        self.recording = self.state / 'recording.mcap'
        self.recording.write_bytes(b'keep this incident')
        self.credential = self.home / '.config/rearguard/device.json'
        self.credential.parent.mkdir(parents=True)
        self.credential.write_text('{"test": "keep pairing"}')
        self.fakebin = self.root / 'fakebin'
        executable(self.fakebin / 'uname', '#!/bin/sh\ncase "$1" in -s) echo Linux;; -m) echo x86_64;; esac\n')
        executable(self.fakebin / 'curl', '''#!/usr/bin/env python3
import json, os, shutil, sys
from pathlib import Path
args=sys.argv[1:]
out=Path(args[args.index('-o')+1])
url=next(a for a in args if a.startswith('https://'))
with open(os.environ['TEST_DOWNLOAD_LOG'],'a') as log: log.write(url+'\\n')
root=Path(os.environ['TEST_FIXTURES'])
shutil.copyfile(root/('manifest.json' if url.endswith('.json') else 'release.tar.gz'),out)
''')
        self.env = {**os.environ, 'HOME': str(self.home), 'REARGUARD_STATE_DIR': str(self.state),
                    'XDG_CONFIG_HOME': str(self.home / '.config'), 'SHELL': '/bin/sh',
                    'PATH': str(self.fakebin) + os.pathsep + os.environ['PATH'],
                    'TEST_DOWNLOAD_LOG': str(self.root / 'downloads'),
                    'TEST_INSTALL_LOG': str(self.root / 'installed-actions'), 'TEST_FIXTURES': str(self.root),
                    # Caller overrides must not redirect updating another installation.
                    'HARNESS_INSTALL_DIR': str(self.root / 'wrong-installation')}
        self.artifact('9.8.7')

    def tearDown(self):
        self.tmp.cleanup()

    def artifact(self, version, bad_hash=False, integration_failure=False):
        package = self.root / ('harness-kernel-' + version)
        executable(package / 'bin/rearguard', '''#!/bin/sh
printf '%s\\n' "$*" >> "$TEST_INSTALL_LOG"
case "$1" in
 --version) echo rearguard VERSION;;
 abi) echo '{}'; [ \"${TEST_ABI_FAIL:-0}\" != 1 ] || exit 11;;
 service) case "$2" in status) echo '{"running":true}';; esac;;
esac
'''.replace('VERSION', version))
        executable(package / 'bin/harness_critic', '#!/bin/sh\nexit 2\n')
        executable(package / 'share/harness/install/install_runtime_deps.sh', '#!/bin/sh\nprintf \'{"runtime_check":true}\\n\'\nif [ "${TEST_RUNTIME_FAIL:-0}" = 1 ]; then\n  printf \'\\033[32mruntime dependency diagnostic\\033[0m\\n\'\n  exit 7\nfi\n')
        # A full upgrade replaces the bundled updater while its copied script runs.
        shutil.copy2(INSTALLER, package / 'share/harness/install/install.sh')
        shutil.copy2(INSTALLER.parent / 'install_integrations.py',
                     package / 'share/harness/install/install_integrations.py')
        shutil.copytree(INSTALLER.parent.parent / 'integrations/so101',
                        package / 'share/harness/integrations/so101', dirs_exist_ok=True)
        if integration_failure:
            (package / 'share/harness/install/install_integrations.py').write_text(
                'import sys\nprint("integration diagnostic: fixture refused layout")\nsys.exit(9)\n')
        (package / 'share/harness/runtime').mkdir(parents=True, exist_ok=True)
        (package / 'share/harness/runtime/edge-runtime.json').write_text('{"critic_activation":"after_profile_setup"}')
        archive = self.root / 'release.tar.gz'
        with tarfile.open(archive, 'w:gz') as tar:
            tar.add(package, arcname=package.name)
        sha = '0'*64 if bad_hash else hashlib.sha256(archive.read_bytes()).hexdigest()
        (self.root / 'manifest.json').write_text(json.dumps({'version': version,
            'artifacts': {'kernel_tarball': {'path': f'harness-kernel-{version}-x86_64-linux-gnu.tar.gz', 'sha256': sha}}}))

    def run_cli(self, *args):
        return subprocess.run([str(self.prefix / 'bin/rearguard'), 'update', *args], env=self.env,
                              capture_output=True, text=True, timeout=30)

    def run_installer(self, *args, terminal=False, env=None):
        command = ['/bin/sh', str(INSTALLER.resolve()), *args]
        invocation_env = {**self.env, **(env or {})}
        if terminal and 'NO_COLOR' not in (env or {}):
            invocation_env.pop('NO_COLOR', None)
        if not terminal:
            return subprocess.run(command, env=invocation_env, text=True,
                                  capture_output=True, timeout=30)
        master, slave = pty.openpty()
        process = subprocess.Popen(command, env=invocation_env, stdin=subprocess.DEVNULL,
                                   stdout=slave, stderr=slave)
        os.close(slave)
        output = b''
        deadline = time.monotonic() + 30
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    process.kill()
                    self.fail('installer PTY timed out')
                if not select.select([master], [], [], remaining)[0]:
                    continue
                try:
                    chunk = os.read(master, 65536)
                except OSError as error:
                    if error.errno == errno.EIO:
                        break
                    raise
                if not chunk:
                    break
                output += chunk
        finally:
            os.close(master)
        return subprocess.CompletedProcess(command, process.wait(timeout=5), output.decode(), '')

    def preserved(self):
        self.assertEqual(self.recording.read_bytes(), b'keep this incident')
        self.assertEqual(self.credential.read_text(), '{"test": "keep pairing"}')
        self.assertFalse((self.root / 'wrong-installation').exists())

    def test_check_only_does_not_replace_or_restart(self):
        before = (self.prefix / 'bin/rearguard').read_bytes()
        result = self.run_cli('--check')
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn('Available: 9.8.7', result.stdout)
        self.assertEqual((self.prefix / 'bin/rearguard').read_bytes(), before)
        self.assertEqual(len((self.root / 'downloads').read_text().splitlines()), 1)
        self.assertFalse((self.root / 'installed-actions').exists())
        self.preserved()

    def test_update_preserves_data_uses_current_prefix_and_restarts(self):
        result = self.run_cli()
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        actions = (self.root / 'installed-actions').read_text()
        self.assertIn('service start\n', actions)
        self.assertIn('service status\n', actions)
        self.assertIn('/releases/download/v9.8.7/', (self.root / 'downloads').read_text())
        self.assertNotIn('{', result.stdout)
        self.assertNotIn('runtime_check', result.stdout)
        self.assertNotIn('\x1b', result.stdout)
        self.preserved()

    def test_same_version_is_a_noop(self):
        self.artifact(CURRENT)
        result = self.run_cli()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('already installed', result.stdout)
        self.assertEqual(len((self.root / 'downloads').read_text().splitlines()), 1)
        self.assertFalse((self.root / 'installed-actions').exists())
        self.preserved()

    def test_checksum_failure_preserves_existing_install(self):
        self.artifact('9.8.7', bad_hash=True)
        before = (self.prefix / 'bin/rearguard').read_bytes()
        result = self.run_cli('--version', '9.8.7')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('sha256 mismatch', result.stderr)
        self.assertEqual((self.prefix / 'bin/rearguard').read_bytes(), before)
        self.assertFalse((self.root / 'installed-actions').exists())
        self.preserved()

    def test_missing_bundled_installer_refuses_update(self):
        (self.prefix / 'share/harness/install/install.sh').unlink()
        result = self.run_cli()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('original installer', result.stderr)
        self.assertFalse((self.root / 'downloads').exists())
        self.preserved()

    def test_bad_arguments_never_download(self):
        for args in (('--version', '../../bad'), ('--version', '1.2.3;exit'), ('--typo',), ('--version',)):
            self.assertNotEqual(self.run_cli(*args).returncode, 0)
        self.assertFalse((self.root / 'downloads').exists())
        self.preserved()

    def test_first_install_uses_readable_results_without_raw_subprocess_output(self):
        fresh_prefix = self.root / r'first\ninstallation'
        result = self.run_installer(env={'HARNESS_INSTALL_DIR': str(fresh_prefix)})
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn('rearguard  Install', result.stdout)
        self.assertIn(str(fresh_prefix), result.stdout)
        self.assertIn('Installed Rearguard CLI 9.8.7', result.stdout)
        self.assertNotIn('{', result.stdout)
        self.assertNotIn('runtime_check', result.stdout)
        self.assertNotIn('\x1b', result.stdout)
        self.assertNotIn('service stop', (self.root / 'installed-actions').read_text())
        self.assertTrue((fresh_prefix / 'bin/rearguard').is_file())
        self.assertIn(str(fresh_prefix / 'bin'), (self.home / '.profile').read_text())
        self.assertEqual(self.recording.read_bytes(), b'keep this incident')
        self.assertEqual(self.credential.read_text(), '{"test": "keep pairing"}')

    def test_installer_pty_uses_only_bronze_and_respects_color_opt_outs(self):
        # Checks stop before program-file replacement; exercise terminal output
        # without touching a daemon or losing the native updater fixture.
        for options in ({'TERM': 'xterm-256color'},
                        {'TERM': 'xterm-256color', 'NO_COLOR': ''},
                        {'TERM': 'xterm-256color', 'NO_COLOR': '1'},
                        {'TERM': 'dumb'}):
            with self.subTest(options=options):
                env = {'REARGUARD_UPDATE_CHECK_ONLY': '1', **options}
                result = self.run_installer(terminal=True, env=env)
                self.assertEqual(result.returncode, 0, result.stdout)
                if 'NO_COLOR' in options or options['TERM'] == 'dumb':
                    self.assertNotIn('\x1b', result.stdout)
                else:
                    self.assertIn('\x1b[38;2;185;130;77m', result.stdout)
                    styles = set(re.findall(r'\x1b\[([0-9;:]*)m', result.stdout))
                    self.assertLessEqual(styles, {'0', '1', '2', '38;2;185;130;77'})
                self.assertIn('Available: 9.8.7', result.stdout)
        self.preserved()

    def test_runtime_failure_keeps_diagnostics_and_does_not_replace_install(self):
        before = (self.prefix / 'bin/rearguard').read_bytes()
        self.env['TEST_RUNTIME_FAIL'] = '1'
        result = self.run_cli()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('runtime dependency diagnostic', result.stderr)
        self.assertIn('✗ Error:', result.stderr)
        self.assertNotIn('\x1b', result.stderr)
        self.assertIn('could not install ROS 2 recording dependencies', result.stderr)
        self.assertEqual((self.prefix / 'bin/rearguard').read_bytes(), before)
        self.assertFalse((self.root / 'installed-actions').exists())
        self.preserved()

    def test_integration_failure_keeps_diagnostics_and_does_not_report_success(self):
        self.artifact('9.8.7', integration_failure=True)
        result = self.run_cli()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('integration diagnostic: fixture refused layout', result.stderr)
        self.assertIn('could not install packaged recovery integrations', result.stderr)
        self.assertNotIn('Recovery and hardware adapters are installed', result.stdout)
        self.assertNotIn('Installed Rearguard CLI', result.stdout)
        self.assertFalse((self.root / 'installed-actions').exists())
        self.preserved()

    def test_abi_failure_keeps_diagnostics_and_does_not_report_success(self):
        self.env['TEST_ABI_FAIL'] = '1'
        result = self.run_cli()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('{}', result.stderr)
        self.assertIn('installed CLI and kernel ABI check failed', result.stderr)
        self.assertNotIn('CLI is ready', result.stdout)
        self.assertNotIn('Installed Rearguard CLI', result.stdout)
        self.assertNotIn('service start', (self.root / 'installed-actions').read_text())
        self.preserved()


if __name__ == '__main__':
    unittest.main()

import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('install_integrations', ROOT/'scripts/install_integrations.py')
installer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(installer)


class IntegrationTests(unittest.TestCase):
    def test_install_is_idempotent_and_preserves_original_launcher(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            hardware, prefix = root/'hardware', root/'edge'
            site = hardware/'.venv/lib/python3.12/site-packages'
            site.mkdir(parents=True)
            python = hardware/'.venv/bin/python'
            python.parent.mkdir(); python.touch()
            launcher = hardware/'run_modal_policy.sh'
            original = '#!/bin/bash\nexec python "${HERE}/modal_policy_node.py" "$@"\n'
            launcher.write_text(original); launcher.chmod(0o755)
            result = subprocess.CompletedProcess([], 0, stdout=str(site)+'\n')
            with patch.object(installer.subprocess, 'run', return_value=result):
                installer.install_so101(hardware, prefix)
                updated = launcher.read_text()
                installer.install_so101(hardware, prefix)
                installer.install_so101(hardware, prefix, check=True)
            self.assertEqual(updated, launcher.read_text())
            self.assertEqual(0o755, launcher.stat().st_mode & 0o777)
            self.assertEqual([original], [p.read_text() for p in (prefix/'integration-backups').glob('*/run_modal_policy.sh')])
            self.assertIn(str(prefix/'share/harness/integrations/so101'), (site/'rearguard_so101.pth').read_text())
            (prefix/'integration-installation.json').write_text(json.dumps({'installations':[
                {'status':'installed','hardware':str(hardware),'python':str(python)}]}))
            with patch.object(installer.subprocess, 'run', return_value=result):
                installer.uninstall_so101(hardware, prefix)
            self.assertEqual(original, launcher.read_text())
            self.assertFalse((site/'rearguard_so101.pth').exists())

    def test_unknown_launcher_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); (root/'.venv/bin').mkdir(parents=True)
            (root/'.venv/bin/python').touch()
            launcher = root/'run_modal_policy.sh'; launcher.write_text('custom launch command\n')
            self.assertEqual('unsupported_launcher', installer.install_so101(root, root/'edge')['status'])
            self.assertEqual('custom launch command\n', launcher.read_text())

    def test_packaged_adapter_matches_first_party_sources(self):
        original = ROOT.parent/'robot/hardware/so101_ros2'
        if not original.is_dir():
            self.skipTest('standalone release checkout')
        packaged = ROOT/'integrations/so101'
        for path in packaged.rglob('*.py'):
            relative = path.relative_to(packaged)
            source = (original/'ws/src/retry_so101_hardware'/relative
                      if relative.parts[0] == 'retry_so101_hardware' else original/relative)
            self.assertEqual(source.read_bytes(), path.read_bytes(), str(relative))


if __name__ == '__main__':
    unittest.main()

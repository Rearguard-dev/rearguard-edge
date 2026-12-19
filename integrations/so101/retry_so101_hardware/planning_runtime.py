"""Launch only the installed MoveIt server with an approved parameter artifact."""
import hashlib
from pathlib import Path
import subprocess
import tempfile


def parameters(config):
    path = Path(config['parameters_file']).expanduser().resolve(strict=True)
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != config['sha256']:
        raise ValueError('Workcell planning parameters differ from the approved artifact')
    return path


class PlanningRuntime:
    def __init__(self,config,scene_service,adapters,scene_apply_service=None):
        from ament_index_python.packages import get_package_prefix
        path = parameters(config)
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != config['sha256']:
            raise ValueError('Workcell planning parameters changed during startup')
        self.directory = tempfile.TemporaryDirectory(prefix='rearguard-planning-')
        frozen = Path(self.directory.name)/'approved.yaml'
        frozen.write_bytes(data);frozen.chmod(0o400)
        executable = Path(get_package_prefix('moveit_ros_move_group'))/'lib/moveit_ros_move_group/move_group'
        try:
            command = [str(executable),'--ros-args','--params-file',str(frozen),
                '-p','allow_trajectory_execution:=false','-p','moveit_manage_controllers:=false',
                '-r','__node:=rearguard_so101_planning',
                '-r','get_planning_scene:='+scene_service,
                '-r','check_state_validity:='+adapters['state_validity_service'],
                '-r','move_action:='+adapters['action']]
            if scene_apply_service is not None:
                command += ['-r','apply_planning_scene:='+scene_apply_service]
            self.child = subprocess.Popen(command,stdin=subprocess.DEVNULL)
        except Exception:
            self.directory.cleanup()
            raise

    def close(self):
        if self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait(timeout=3)
        self.directory.cleanup()

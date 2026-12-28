"""Exercise the public setup command against isolated image and git stand-ins."""
import os
import shutil
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from gazebo.runtime import FILES, REVISIONS, verify
from prepare_station import ROOT


class GazeboSetup(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.target = self.root / '.run/px4-gazebo'
        self.package = self.root / 'package'
        for name in (*FILES, 'bin/px4', 'bin/px4-gz_bridge'):
            file = self.package / name
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(b'fixture')
            if name.startswith('bin/'):
                file.chmod(0o700)
        shutil.copyfile(REVISIONS, self.package / 'revision')
        shutil.copytree(self.package, self.target)
        (self.root / '.run/workshop-actor.dae').write_text('cached')
        (self.root / 'src/workshop/.git').mkdir(parents=True)
        shutil.copytree(ROOT / 'containers', self.root / 'containers')
        for name in ('robotnik.sh', 'practice/drone/px4-revisions.txt', 'practice/drone/gazebo/build.sh',
                     'practice/drone/gazebo/runtime.py'):
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        (self.root / "practice/oath").mkdir(parents=True, exist_ok=True)
        (self.root / 'practice/oath/bootstrap.sh').write_text('exit 0\n')
        self.script('git', """
if [[ "$3" == remote ]]; then
    echo https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop.git
elif [[ "$3 $4" == 'submodule update' ]]; then
    mkdir -p src/workshop/src/{rbwatcher_behaviors,simple_person_detector/simple_person_detector}
    touch src/workshop/src/rbwatcher_behaviors/package.xml
    touch src/workshop/src/simple_person_detector/simple_person_detector/detector_node.py
fi
""")
        self.script('podman', """
case "$1" in
  image) test -e "${3##*:}" ;;
  build)
    test -d .build-context
    [[ -f "${@: -2:1}" ]]
    touch "${3##*:}"
    echo "build $3" >> actions ;;
  run)
    echo run >> actions
    [[ "$*" == *":/px4-revisions.txt:ro"* ]]
    if [[ -n "$RB_BUILD_CA" ]]; then
        [[ "$*" == *"$RB_BUILD_CA:/run/rb-build-ca.pem:ro"* ]]
        [[ "$*" == *"GIT_SSL_CAINFO=/run/rb-build-ca.pem"* ]]
        [[ "$*" == *"PIP_CERT=/run/rb-build-ca.pem"* ]]
    fi
    for item in "$@"; do
      if [[ "$item" == *:/opt/rb-px4 ]]; then
        cp -a package/. "${item%:*}"
        [[ "$FAIL" == no ]] || exit 37
        exit 0
      fi
    done
    exit 1 ;;
  *) exit 2 ;;
esac
""")
        self.log = self.root / 'actions'
        self.log.touch()

    def script(self, name, body):
        executable = self.root / name
        executable.write_text('#!/bin/bash\nset -e\n' + body)
        executable.chmod(0o700)

    def setup_command(self, fail=False, bundle='', command='setup'):
        env = dict(os.environ, PATH=f'{self.root}:{os.environ["PATH"]}', FAIL='yes' if fail else 'no',
                   RB_BUILD_CA=str(bundle))
        process = subprocess.run(['bash', 'robotnik.sh', command, '--gazebo'], cwd=self.root,
                                 env=env, capture_output=True, text=True, timeout=10)
        self.assertEqual(process.returncode, 37 if fail else 0, process.stdout + process.stderr)

    def test_cached_flight_package_does_not_hide_missing_images_or_mounts(self):
        self.setup_command()
        self.assertEqual(self.log.read_text().splitlines(), ['build localhost/liang-rbwatcher:jazzy',
                                                            'build localhost/liang-rbwatcher:jazzy-cyclone'])
        self.log.write_text('')
        (self.root / 'jazzy-cyclone').unlink()
        package = self.root / 'src/workshop/src/rbwatcher_behaviors/package.xml'
        package.unlink()
        self.setup_command()
        self.assertTrue(package.is_file())
        self.assertEqual(self.log.read_text().splitlines(), ['build localhost/liang-rbwatcher:jazzy-cyclone'])
        self.setup_command(command='oath-setup')
        self.assertEqual(len(self.log.read_text().splitlines()), 1)

    def test_setup_downloads_actor_once_and_scopes_the_ca_to_build_steps(self):
        actor = self.root / '.run/workshop-actor.dae'
        actor.unlink()
        bundle = self.root / 'public bundle.pem'
        bundle.write_text('illustrative public certificate')
        (self.target / 'revision').write_text('stale')
        self.script('curl', """
[[ "$1" == --cacert && "$2" == "$RB_BUILD_CA" ]]
echo download >> actions
head -c 120000 /dev/zero
""")
        self.setup_command(bundle=bundle)
        self.assertEqual(actor.stat().st_size, 120000)
        self.setup_command()
        self.assertEqual(self.log.read_text().splitlines().count('download'), 1)
        self.assertEqual(self.log.read_text().splitlines().count('run'), 1)

    def test_single_layer_build_selects_core_only_on_vfs_and_recovers_runtime_tag(self):
        # Restrict PATH so a real Podman or Docker on the test machine can never be called.
        (self.root / 'podman').rename(self.root / 'unused')
        for name in ('mkdir', 'touch', 'cp', 'python3', 'flock', 'dirname', 'bash'):
            (self.root / name).symlink_to(shutil.which(name))
        self.script('docker', """
case "$1" in
  info) echo "$TEST_DRIVER" ;;
  image)
    if [[ "$3" == --format ]]; then echo 1; else test -e "${3##*:}"; fi ;;
  build)
    [[ "$DOCKER_BUILDKIT" == 1 ]]
    [[ "$*" == *"-t localhost/liang-rbwatcher:jazzy -t localhost/liang-rbwatcher:jazzy-cyclone"* ]]
    [[ "${@: -2:1}" == */containers/WorkshopVfs.Containerfile ]]
    test -s "${@: -2:1}"
    if [[ "$TEST_DRIVER" == vfs ]]; then
        [[ "$*" == *"--build-arg ROS_IMAGE=docker.io/library/ros:jazzy-ros-core"* ]]
    else
        [[ "$*" != *"ROS_IMAGE="* ]]
    fi
    if [[ -n "$RB_BUILD_CA" ]]; then
        [[ "$*" == *"--secret id=build_ca,src=$RB_BUILD_CA"* ]]
    else
        [[ "$*" != *"--secret"* ]]
    fi
    touch jazzy jazzy-cyclone
    echo single >> actions ;;
  tag)
    [[ "$3" == localhost/liang-rbwatcher:jazzy-cyclone ]]
    touch jazzy-cyclone
    echo recovered >> actions ;;
  *) exit 4 ;;
esac
""")
        bundle = self.root / 'example-ca'
        bundle.write_text('test only')
        for driver, ca in (('vfs', ''), ('vfs', str(bundle)), ('overlay2', str(bundle))):
            env = dict(os.environ, PATH=str(self.root), RB_BUILD_CA=ca, TEST_DRIVER=driver)
            for _ in range(2):
                subprocess.run(['bash', 'robotnik.sh', 'setup', '--gazebo'], cwd=self.root,
                               env=env, capture_output=True, text=True, timeout=10, check=True)
                (self.root / 'jazzy-cyclone').unlink()
            (self.root / 'jazzy').unlink()
        self.assertEqual(self.log.read_text().splitlines(), ['single', 'recovered'] * 3)

    def test_partial_or_stale_package_replaced_only_after_success(self):
        (self.target / 'revision').write_text('stale')
        self.setup_command(fail=True)
        self.assertEqual((self.target / 'revision').read_text(), 'stale')
        self.setup_command()
        verify(self.target)
        previous, = (self.root / '.run').glob('px4-build.*/previous/revision')
        self.assertEqual(previous.read_text(), 'stale')
        (self.target / 'models/mono_cam/model.sdf').unlink()
        self.setup_command()
        verify(self.target)
        self.assertEqual(self.log.read_text().splitlines().count('run'), 3)

    def test_help_lists_neutral_commands_and_compat_aliases(self):
        process = subprocess.run(['bash', 'robotnik.sh', '--help'], cwd=self.root,
                                 capture_output=True, text=True, timeout=10, check=True)
        for token in ('setup ', 'test ', 'sim ', 'sim-air', 'sim-gz', 'sim-ctl', 'sim-map', '兼容别名'):
            self.assertIn(token, process.stdout)

    def test_verify_and_headless_run_without_display_and_skip_missing_detector_mount(self):
        (self.root / 'jazzy').touch()
        (self.root / 'jazzy-cyclone').touch()
        self.script('podman', """
case "$1" in
  image) exit 0 ;;
  run)
    [[ "$*" == *"-e RB_HEADLESS=1"* ]]
    [[ "$*" != *"detector_node.py:ro"* ]]
    [[ "$*" != *"rb-behaviors:ro"* ]]
    echo "run $*" >> actions
    exit 0 ;;
  *) exit 2 ;;
esac
""")
        env = {k: v for k, v in os.environ.items() if k != 'DISPLAY'}
        env['PATH'] = f'{self.root}:{env["PATH"]}'
        for args in (['verify', 'fleet'], ['headless']):
            process = subprocess.run(['bash', 'robotnik.sh', *args], cwd=self.root,
                                     env=env, capture_output=True, text=True, timeout=10)
            self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
        lines = self.log.read_text().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertIn('_verify fleet', lines[0])
        self.assertIn('_bringup false 0', lines[1])

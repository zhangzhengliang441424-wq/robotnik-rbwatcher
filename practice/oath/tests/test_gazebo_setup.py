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
        (self.root / 'src/workshop/.git').mkdir(parents=True)
        for name in ('robotnik.sh', 'practice/oath/px4-revisions.txt', 'practice/oath/gazebo/build.sh',
                     'practice/oath/gazebo/runtime.py'):
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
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
    touch "${3##*:}"
    echo "build $3" >> actions ;;
  run)
    echo run >> actions
    [[ "$*" == *":/px4-revisions.txt:ro"* ]]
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

    def setup_command(self, fail=False):
        env = dict(os.environ, PATH=f'{self.root}:{os.environ["PATH"]}', FAIL='yes' if fail else 'no')
        process = subprocess.run(['bash', 'robotnik.sh', 'oath-setup', '--gazebo'], cwd=self.root,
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
        self.setup_command()
        self.assertEqual(len(self.log.read_text().splitlines()), 1)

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

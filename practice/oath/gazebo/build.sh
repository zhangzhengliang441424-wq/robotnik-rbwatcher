#!/usr/bin/env bash
# Runs inside a disposable Jazzy runtime container. No host toolchain or PX4 source is mounted.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
prefix=/opt/rb-px4
source_dir=/opt/px4-src
read -r revision < /px4-revisions.txt

if [[ "${1:-}" != --package-only ]]; then
    export DEBIAN_FRONTEND=noninteractive
    apt-get update
    apt-get install -y --no-install-recommends git python3-dev python3-venv ninja-build ccache libxml2-utils
    git clone --depth 1 --branch v1.16.2 https://github.com/PX4/PX4-Autopilot.git "$source_dir"
    cd "$source_dir"
    [[ "$(git rev-parse HEAD)" == "$revision" ]]
    git submodule update --init --depth 1 Tools/simulation/gz
    python3 -m venv --system-site-packages /opt/px4-env
    source /opt/px4-env/bin/activate
    python -m pip install 'empy==3.3.4' pyros-genmsg kconfiglib jsonschema jinja2 packaging pyyaml toml numpy future sympy pyserial pymavlink
    make -j"${OATH_BUILD_JOBS:-2}" px4_sitl_default
fi

cd "$source_dir"
[[ "$(git rev-parse HEAD)" == "$revision" ]]
[[ -x build/px4_sitl_default/bin/px4-gz_bridge ]]
mkdir -p "$prefix/models"
cp -a build/px4_sitl_default/{bin,etc} "$prefix/"
cp -a Tools/simulation/gz/models/{x500,x500_base,x500_mono_cam_down,mono_cam} "$prefix/models/"
cp LICENSE "$prefix/PX4-LICENSE"
# Only modify our local copy. Keep rendering affordable when two RB-Watchers also stream RGB-D.
sed -i -e 's/<width>1280/<width>640/' -e 's/<height>960/<height>480/' \
    -e 's/<update_rate>30</<update_rate>5</' "$prefix/models/mono_cam/model.sdf"
/opt/px4-env/bin/python -m pip install --ignore-installed --target "$prefix/python" \
    'pymavlink==2.4.50' 'Pillow>=10,<14'
PYTHONPATH="$prefix/python:$PYTHONPATH" /usr/bin/python3 -c \
    'from gz.transport13 import Node; from gz.msgs10.image_pb2 import Image; from pymavlink.dialects.v20 import common; import PIL.Image'
git rev-parse HEAD > "$prefix/revision"
git -C Tools/simulation/gz rev-parse HEAD >> "$prefix/revision"
cmp /px4-revisions.txt "$prefix/revision"
echo "PX4 Gazebo runtime ready"

#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
if [[ -f install/local_setup.bash ]]; then source install/local_setup.bash; fi
export PATH="$HOME/.local/bin:$PATH"
command -v uv >/dev/null || { echo "Install uv in rovc-gpu first."; exit 1; }
/usr/bin/python3 -c 'import sys; assert sys.version_info[:2] == (3,12)'
unset VIRTUAL_ENV
export UV_PROJECT_ENVIRONMENT="$PWD/.venv"
if [[ -e .venv || -L .venv ]]; then
  [[ -f .venv/.rovc-uv ]] || { echo "Existing .venv left untouched. Check it before continuing."; exit 1; }
else
  uv venv --python /usr/bin/python3 --system-site-packages .venv
  touch .venv/.rovc-uv
fi
touch .venv/COLCON_IGNORE
grep -qxF '/.venv/' .gitignore 2>/dev/null || printf '\n/.venv/\n' >> .gitignore
uv sync --locked --python /usr/bin/python3
uv run --no-sync python -c 'import rclpy, numpy, matplotlib.pyplot; from nav_msgs.msg import Odometry; print("ROS imports OK, NumPy", numpy.__version__, "Matplotlib", matplotlib.__version__)'

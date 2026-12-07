#!/usr/bin/env bash
# Fake-bus walkthrough of the driver. Run from the colcon workspace after `colcon build`.
source /opt/ros/jazzy/setup.bash
source install/setup.bash
exec timeout 90 python3 "$(dirname "$0")/demo_fake.py"

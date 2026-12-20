# Troubleshooting

## Build prerequisites

The verified development host uses Homebrew ROS 2 Jazzy at `/opt/homebrew/opt/ros2-jazzy` and Python 3.11.
Source the ROS setup before package creation or the first build.
When a shell has `set -u` enabled, temporarily disable it while sourcing ROS setup files.

## No sites are installed

This framework does not ship a concrete site. Supply `BIG_ROS2_SITE` or configure `BIG_ROS2_SITES_DIR`.

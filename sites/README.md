# External sites

Site data lives in an independent site repository, by default `../big-ros2-sites/<site_id>`.
To select a site by id, add a symlink here or set `BIG_ROS2_SITES_DIR`.
To select a site at an arbitrary location, set `BIG_ROS2_SITE` to its absolute `site.yaml` path.
Concrete site files and symlinks in this directory are intentionally ignored by Git.

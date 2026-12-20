"""检查 PGM/YAML 地图，并确认 site 的 task 点位是否落在空闲格。

用法：
  python3 -m big_ros2_mapping.map_check <地图.yaml> --site <site.yaml>

退出码：
  0 = 地图可读；若 site 配置了 task，则所有点位都是空闲格
  1 = 有点位不在地图内或不是空闲格
  2 = 文件 / 格式 / site 配置错误
"""
import argparse
import math
import sys
from pathlib import Path

import yaml

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile

FREE_MIN = 250          # map_saver_cli: 空闲 254, 未知 205, 障碍 0
OCCUPIED_MAX = 50
LOCAL_FREE_RADIUS_M = 0.3
LOCAL_FREE_RATIO_MIN = 0.5


def read_pgm(path: Path):
    """读取二进制 PGM (P5)，返回 (width, height, maxval, pixels)。

    不依赖 Pillow / OpenCV；只解析 PGM 头部和原始像素。
    """
    data = path.read_bytes()
    if not data.startswith(b'P5'):
        raise ValueError(f'{path} 不是二进制 PGM (P5)')

    pos = 2
    tokens = []
    while len(tokens) < 3:
        while pos < len(data) and data[pos:pos + 1] in b' \t\r\n':
            pos += 1
        if pos >= len(data):
            raise ValueError(f'{path} 头部被截断')
        if data[pos:pos + 1] == b'#':
            while pos < len(data) and data[pos:pos + 1] != b'\n':
                pos += 1
            continue
        start = pos
        while pos < len(data) and data[pos:pos + 1] not in b' \t\r\n':
            pos += 1
        tokens.append(int(data[start:pos]))

    width, height, maxval = tokens
    # maxval 之后只允许一个空白字符；兼容 CRLF。
    if data[pos:pos + 2] == b'\r\n':
        pos += 2
    elif data[pos:pos + 1] in b' \t\r\n':
        pos += 1
    else:
        raise ValueError(f'{path} 在 maxval 后缺少空白字符')

    expected = width * height
    pixels = data[pos:pos + expected]
    if len(pixels) != expected:
        raise ValueError(
            f'{path} 像素数据不足：期望 {expected} 字节，实际 {len(pixels)}')
    return width, height, maxval, pixels


def _read_map_yaml(path):
    meta = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(meta, dict):
        raise ValueError(f'{path} 顶层必须是映射')
    resolution = meta.get('resolution')
    if (isinstance(resolution, bool) or not isinstance(resolution, (int, float))
            or not math.isfinite(float(resolution)) or float(resolution) <= 0):
        raise ValueError(f'{path} 的 resolution 必须是正数')
    origin = meta.get('origin')
    if not isinstance(origin, list) or len(origin) < 2:
        raise ValueError(f'{path} 的 origin 至少要有 2 个值')
    values = []
    for value in origin[:2]:
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(float(value))):
            raise ValueError(f'{path} 的 origin 必须是数字')
        values.append(float(value))
    image = meta.get('image')
    if not isinstance(image, str) or not image:
        raise ValueError(f'{path} 缺少 image')
    image_path = Path(image)
    if image_path.is_absolute() or image_path.name != image:
        raise ValueError(f'{path} 的 image 必须是同目录下的文件名: {image!r}')
    return float(resolution), values[0], values[1], path.parent / image


def _site_points(site):
    if site.task is None:
        return None
    points = [(waypoint.name, waypoint.x, waypoint.y)
              for waypoint in site.task.waypoints]
    if site.task.charging_point is not None:
        charging = site.task.charging_point
        points.append((charging.name, charging.x, charging.y))
    return points


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', type=Path, help='地图 YAML 文件（候选/正式/任意路径）')
    parser.add_argument('--site', required=True, help='site.yaml 路径')
    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        return exc.code

    try:
        site = load_site_and_profile(args.site)
    except (ConfigError, OSError, ValueError) as exc:
        print(f'读取 site 失败: {exc}', file=sys.stderr)
        return 2

    try:
        resolution, origin_x, origin_y, pgm_path = _read_map_yaml(args.map_yaml)
    except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f'读取地图 YAML 失败: {exc}', file=sys.stderr)
        return 2

    try:
        width, height, maxval, pixels = read_pgm(pgm_path)
    except (OSError, ValueError) as exc:
        print(f'读取 PGM 失败: {exc}', file=sys.stderr)
        return 2

    total = width * height
    occupied = sum(1 for p in pixels if p < OCCUPIED_MAX)
    free = sum(1 for p in pixels if p >= FREE_MIN)
    unknown = total - occupied - free

    print(f'map_yaml   = {args.map_yaml}')
    print(f'pgm        = {pgm_path}')
    print(f'size       = {width} x {height}  (maxval={maxval})')
    print(f'resolution = {resolution} m/格')
    print(f'origin     = [{origin_x}, {origin_y}, ...]')
    print(f'free={free} occupied={occupied} unknown={unknown} total={total}')
    if total:
        print(f'free_ratio = {free / total:.1%}')

    points = _site_points(site)
    if points is None:
        print('未配置点位，跳过点位检查')
        return 0

    print(f'frame_id   = {site.task.frame_id}')
    print()
    print(f'{"name":14s} {"pixel":>14s} {"value":>6s} '
          f'{"free_0.3m":>11s} {"status":>8s}')

    radius = max(1, int(LOCAL_FREE_RADIUS_M / resolution))
    failures = 0
    for name, x, y in points:
        mx = math.floor((x - origin_x) / resolution)
        my = height - 1 - math.floor((y - origin_y) / resolution)

        pixel = f'({mx},{my})'
        if not (0 <= mx < width and 0 <= my < height):
            print(f'{name:14s} {pixel:>14s} {"-":>6s} '
                  f'{"-":>11s} {"OUT_OF_MAP":>8s}')
            failures += 1
            continue

        value = pixels[my * width + mx]
        free_n = 0
        total_n = 0
        for yy in range(max(0, my - radius), min(height, my + radius + 1)):
            row = yy * width
            for xx in range(max(0, mx - radius), min(width, mx + radius + 1)):
                total_n += 1
                if pixels[row + xx] >= FREE_MIN:
                    free_n += 1
        ratio = free_n / total_n if total_n else 0.0

        if value < FREE_MIN:
            status = 'NOT_FREE'
            failures += 1
        elif ratio < LOCAL_FREE_RATIO_MIN:
            status = 'WARN'
        else:
            status = 'OK'

        ratio_text = f'{ratio:.0%}'
        print(f'{name:14s} {pixel:>14s} {value:>6d} '
              f'{ratio_text:>11s} {status:>8s}')

    print()
    if failures:
        print(f'结果：{failures} 个点位不可用，先不要进入导航阶段。')
        return 1
    print('结果：所有点位在空闲格。')
    return 0


if __name__ == '__main__':
    sys.exit(main())

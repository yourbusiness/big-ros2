"""候选地图转正、回退、列出。只做文件操作，不依赖 ROS。

目录约定（maps_dir 是 <site>/map）：
  maps_dir/<名字>.pgm + .yaml                   正式地图
  maps_dir/candidates/<时间戳>/<名字>.pgm + .yaml  候选地图
  maps_dir/backup/<时间戳>/<名字>.pgm + .yaml      转正时被替换下来的旧正式地图

用法：
  python3 -m big_ros2_mapping.map_promote list     --maps-dir <map 目录> --name <名字>
  python3 -m big_ros2_mapping.map_promote promote  --maps-dir <map 目录> --name <名字> [--candidate <时间戳>]
  python3 -m big_ros2_mapping.map_promote rollback --maps-dir <map 目录> --name <名字> --to <时间戳>

退出码：0 = 完成；1 = 拒绝执行（原因见输出）；2 = 参数或文件读写错误。
"""
import argparse
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_USAGE = 2
SUFFIXES = ('pgm', 'yaml')


@dataclass
class Result:
    """一次转正 / 回退的结果。ok 为 False 时 message 里写的是拒绝原因。"""
    ok: bool
    message: str


def _component(label, value):
    if (not isinstance(value, str) or value in ('', '.', '..')
            or '/' in value or '\\' in value or '\x00' in value):
        raise ValueError(f'{label} 非法目录名: {value!r}')
    return value


def pair_state(directory, name):
    """一个目录里这对地图文件的状态：PAIR / NONE / BROKEN。"""
    directory = Path(directory)
    exists = [(directory / f'{name}.{suffix}').exists() for suffix in SUFFIXES]
    if all(exists):
        return 'PAIR'
    return 'NONE' if not any(exists) else 'BROKEN'


def map_state(maps_dir, name):
    """正式地图当前的状态。"""
    _component('name', name)
    return pair_state(Path(maps_dir), name)


def _copy_pair(source, target, name):
    """把 source 下的一对地图拷到 target 下。先各写临时文件再改名，避免留下写了一半的文件。"""
    target.mkdir(parents=True, exist_ok=True)
    staged = []
    try:
        for suffix in SUFFIXES:
            temporary = target / f'{name}.{suffix}.tmp'
            shutil.copyfile(source / f'{name}.{suffix}', temporary)
            staged.append((temporary, target / f'{name}.{suffix}'))
    except OSError:
        for temporary, _ in staged:
            temporary.unlink(missing_ok=True)
        raise
    for temporary, final in staged:
        temporary.replace(final)


def promote(maps_dir, name, stamp=''):
    """把候选 maps_dir/candidates/<stamp> 换成正式地图；已有正式地图时先备份。"""
    _component('name', name)
    maps_dir = Path(maps_dir)
    if stamp:
        _component('candidate', stamp)
    candidate = maps_dir / 'candidates' / stamp

    state = pair_state(candidate, name)
    if state == 'NONE':
        return Result(False, f'找不到候选地图 {candidate}')
    if state == 'BROKEN':
        return Result(False, f'候选地图不成对（BROKEN）：{candidate}，先人工检查')

    # map_saver_cli 把保存时的文件名写进 image:。存完又改过名的候选，YAML 和 pgm 对不上，
    # map_server 会加载失败，所以在这里拦住。
    metadata = yaml.safe_load(
        (candidate / f'{name}.yaml').read_text(encoding='utf-8'))
    if not isinstance(metadata, dict):
        raise ValueError(
            f'候选地图 YAML 顶层必须是映射: {candidate / f"{name}.yaml"}')
    image = metadata.get('image')
    if image != f'{name}.pgm':
        return Result(
            False, f'候选地图的 YAML 里 image 是 {image!r}，不是 {name}.pgm：'
                   '这张图被改过名，map_server 加载不了。回到存图那一步重新存一份候选')

    current = pair_state(maps_dir, name)
    if current == 'BROKEN':
        return Result(
            False, f'正式地图不成对（BROKEN）：{maps_dir} 下 {name}.pgm 和 {name}.yaml '
                   '只有一个。从 backup/ 拷回缺的那个，或删掉落单的那个，再重试')

    backup_dir = maps_dir / 'backup' / stamp
    if current == 'PAIR':
        if backup_dir.exists():
            return Result(
                False, f'{backup_dir} 已经存在：候选 {stamp} 转正过了，不重复替换，'
                       '以免覆盖当时备份下来的旧图')
        _copy_pair(maps_dir, backup_dir, name)

    _copy_pair(candidate, maps_dir, name)
    if current == 'PAIR':
        return Result(True, f'已转正：候选 {stamp} → 正式地图 {name}；'
                            f'被替换的旧图备份在 {backup_dir}')
    return Result(True, f'已转正（首次建图）：候选 {stamp} → 正式地图 {name}')


def rollback(maps_dir, name, stamp):
    """把 maps_dir/backup/<stamp> 下的一份旧图恢复成正式地图。"""
    _component('name', name)
    _component('to', stamp)
    maps_dir = Path(maps_dir)
    backup_dir = maps_dir / 'backup' / stamp
    if pair_state(backup_dir, name) != 'PAIR':
        return Result(False, f'找不到成对的备份 {backup_dir}')

    _copy_pair(backup_dir, maps_dir, name)
    return Result(True, f'已回退：backup/{stamp} → 正式地图 {name}')


def _stamps(maps_dir, kind, name):
    """candidates/ 或 backup/ 下地图成对的目录名，新的在前。"""
    root = Path(maps_dir) / kind
    if not root.is_dir():
        return []
    complete = [path.name for path in root.iterdir()
                if path.is_dir() and pair_state(path, name) == 'PAIR']
    return sorted(complete, reverse=True)


def newest_candidate(maps_dir, name):
    """最新的一份候选地图的时间戳；没有成对的候选时返回 None。"""
    _component('name', name)
    stamps = _stamps(maps_dir, 'candidates', name)
    return stamps[0] if stamps else None


def _listing(maps_dir, name):
    state_labels = {
        'PAIR': f'PAIR（{name}.pgm 和 {name}.yaml 成对）',
        'NONE': 'NONE（还没有正式地图）',
        'BROKEN': 'BROKEN（两个文件只有一个，先人工处理）',
    }
    lines = [f'正式地图：{state_labels[map_state(maps_dir, name)]}']
    for kind, title in (('candidates', '候选地图（新 → 旧）'), ('backup', '旧图备份（新 → 旧）')):
        stamps = _stamps(maps_dir, kind, name)
        lines.append(f'{title}：' if stamps else f'{title}：无')
        lines.extend(f'  {stamp}' for stamp in stamps)
    return '\n'.join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    for command, help_text in (('promote', '把候选地图换成正式地图'),
                               ('rollback', '把一份备份恢复成正式地图'),
                               ('list', '列出正式地图状态、候选和备份')):
        sub = commands.add_parser(command, help=help_text)
        sub.add_argument('--maps-dir', type=Path, required=True, help='map 目录')
        sub.add_argument('--name', required=True, help='地图主文件名')
        if command == 'promote':
            sub.add_argument('--candidate', default='',
                             help='候选目录名（时间戳）；不填则取最新的一份候选')
        if command == 'rollback':
            sub.add_argument('--to', required=True, help='备份目录名（时间戳）')

    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        return exc.code

    try:
        if args.command == 'list':
            print(_listing(args.maps_dir, args.name))
            return EXIT_OK
        if args.command == 'promote':
            stamp = args.candidate or newest_candidate(args.maps_dir, args.name) or ''
            result = promote(args.maps_dir, args.name, stamp)
        else:
            result = rollback(args.maps_dir, args.name, args.to)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f'读写地图文件失败：{exc}', file=sys.stderr)
        return EXIT_USAGE

    print(result.message)
    return EXIT_OK if result.ok else EXIT_REFUSED


if __name__ == '__main__':
    sys.exit(main())

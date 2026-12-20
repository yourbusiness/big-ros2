"""map_promote 行为：正式地图状态识别、转正、回退、列出；名字必须显式传入。"""
import pytest

from big_ros2_mapping import map_promote

NAME = 'map_a'
STAMP = '20261213_100000'


def write_pair(directory, tag):
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f'{NAME}.pgm').write_text(f'PGM-{tag}\n')
    (directory / f'{NAME}.yaml').write_text(
        f'image: {NAME}.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n# tag={tag}\n')
    return directory


def tag_of(path):
    last_line = path.read_text().splitlines()[-1]
    return last_line.split('tag=')[1] if 'tag=' in last_line else last_line.replace('PGM-', '')


def official(maps_dir):
    return maps_dir / f'{NAME}.pgm', maps_dir / f'{NAME}.yaml'


def test_state_is_none_pair_broken(tmp_path):
    assert map_promote.map_state(tmp_path, NAME) == 'NONE'
    write_pair(tmp_path, 'old')
    assert map_promote.map_state(tmp_path, NAME) == 'PAIR'
    (tmp_path / f'{NAME}.pgm').unlink()
    assert map_promote.map_state(tmp_path, NAME) == 'BROKEN'


def test_promote_first_time_copies_candidate_without_backup(tmp_path):
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    result = map_promote.promote(tmp_path, NAME, STAMP)
    assert result.ok, result.message
    assert tag_of(official(tmp_path)[0]) == 'new'
    assert tag_of(official(tmp_path)[1]) == 'new'
    assert not (tmp_path / 'backup').exists()


def test_promote_backs_up_previous_official_and_refuses_twice(tmp_path):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    assert map_promote.promote(tmp_path, NAME, STAMP).ok
    backup = tmp_path / 'backup' / STAMP
    assert tag_of(backup / f'{NAME}.pgm') == 'old'
    assert tag_of(official(tmp_path)[0]) == 'new'

    second = map_promote.promote(tmp_path, NAME, STAMP)
    assert not second.ok
    assert tag_of(backup / f'{NAME}.pgm') == 'old'


def test_promote_refuses_broken_or_missing_candidate_and_wrong_image(tmp_path):
    write_pair(tmp_path, 'old')
    assert not map_promote.promote(tmp_path, NAME, '20990101_000000').ok
    assert not map_promote.promote(tmp_path, NAME, '').ok
    candidate = write_pair(tmp_path / 'candidates' / STAMP, 'new')
    (candidate / f'{NAME}.yaml').write_text('image: other.pgm\n')
    result = map_promote.promote(tmp_path, NAME, STAMP)
    assert not result.ok and 'image' in result.message
    assert tag_of(official(tmp_path)[0]) == 'old'


def test_rollback_restores_backup_and_refuses_missing(tmp_path):
    write_pair(tmp_path / 'backup' / STAMP, 'old')
    write_pair(tmp_path, 'new')
    assert map_promote.rollback(tmp_path, NAME, STAMP).ok
    assert tag_of(official(tmp_path)[0]) == 'old'
    assert not map_promote.rollback(tmp_path, NAME, '20990101_000000').ok


def test_newest_candidate_ignores_incomplete_directory(tmp_path):
    write_pair(tmp_path / 'candidates' / '20261213_090000', 'a')
    write_pair(tmp_path / 'candidates' / STAMP, 'b')
    lonely = tmp_path / 'candidates' / '20261213_110000'
    lonely.mkdir(parents=True)
    (lonely / f'{NAME}.pgm').write_text('PGM-c\n')
    assert map_promote.newest_candidate(tmp_path, NAME) == STAMP
    assert map_promote.newest_candidate(tmp_path / 'empty', NAME) is None


def test_cli_requires_explicit_name_and_rejects_traversal(tmp_path, capsys):
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    assert map_promote.main(['list', '--maps-dir', str(tmp_path)]) == 2
    assert map_promote.main(
        ['promote', '--maps-dir', str(tmp_path), '--name', '../evil']) == 2
    assert not official(tmp_path)[0].exists()


def test_promote_rejects_non_mapping_candidate_yaml(tmp_path):
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    (tmp_path / 'candidates' / STAMP / f'{NAME}.yaml').write_text(
        '- not a mapping\n', encoding='utf-8')
    assert map_promote.main([
        'promote', '--maps-dir', str(tmp_path),
        '--name', NAME, '--candidate', STAMP]) == 2
    assert not official(tmp_path)[0].exists()


def test_cli_list_promote_and_traversal_rejected(tmp_path, capsys):
    write_pair(tmp_path, 'old')
    write_pair(tmp_path / 'candidates' / STAMP, 'new')
    assert map_promote.main(
        ['list', '--maps-dir', str(tmp_path), '--name', NAME]) == 0
    out = capsys.readouterr().out
    assert 'PAIR' in out and STAMP in out
    assert map_promote.main(
        ['promote', '--maps-dir', str(tmp_path), '--name', NAME]) == 0
    assert tag_of(official(tmp_path)[0]) == 'new'
    with pytest.raises(ValueError, match='非法'):
        map_promote.rollback(tmp_path, NAME, '../backup')

from dataclasses import dataclass

from ._validation import read_yaml, require_keys, require_mapping, require_number


class DockPoseError(ValueError):
    pass


@dataclass(frozen=True)
class DockPose:
    x: float
    y: float
    yaw: float


def load_dock_pose(path):
    try:
        data = read_yaml(path, 'dock.yaml ')
        require_mapping(data, 'dock.yaml', ('x', 'y', 'yaw'))
        require_keys(data, 'dock.yaml', ('x', 'y', 'yaw'))
        return DockPose(**{
            key: require_number(data[key], f'dock.yaml.{key}')
            for key in ('x', 'y', 'yaw')
        })
    except ValueError as exc:
        raise DockPoseError(str(exc)) from exc


def launch_value(value):
    text = repr(float(value))
    if 'e' in text or 'E' in text:
        text = f'{float(value):.9f}'
    if text.endswith('.'):
        text += '0'
    integer, _, fraction = text.partition('.')
    return f'{integer}.{fraction.ljust(2, "0")}'

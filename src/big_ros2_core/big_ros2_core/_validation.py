from dataclasses import fields
import math
from pathlib import Path

import yaml


def field_names(dataclass_type):
    """dataclass 的字段名元组，按声明顺序。"""
    return tuple(item.name for item in fields(dataclass_type))


def read_yaml(path, label):
    path = Path(path).expanduser()
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'{label}读取失败: {path}: {exc}') from exc
    if not isinstance(data, dict):
        raise ValueError(f'{label}顶层必须是映射: {path}')
    return data


def require_mapping(value, label, allowed):
    if not isinstance(value, dict):
        raise ValueError(f'{label} 必须是映射')
    if allowed is not None:
        unknown = sorted(str(key) for key in set(value) - set(allowed))
        if unknown:
            raise ValueError(f'{label} 包含未知字段: {", ".join(unknown)}')
    return value


def require_keys(data, label, required):
    missing = [key for key in required if key not in data]
    if missing:
        raise ValueError(f'{label} 缺少键（必填字段）: {", ".join(missing)}')


def require_string(value, label, nonempty=True):
    if not isinstance(value, str):
        raise ValueError(f'{label} 必须是字符串')
    value = value.strip()
    if nonempty and not value:
        raise ValueError(f'{label} 必须是非空字符串')
    return value


def require_bool(value, label):
    if not isinstance(value, bool):
        raise ValueError(f'{label} 必须是 true 或 false')
    return value


def require_number(value, label, minimum=None, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label} 必须是有限数字')
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'{label} 必须是有限数字')
    if positive and number <= 0:
        raise ValueError(f'{label} 必须大于 0')
    if minimum is not None and number < minimum:
        raise ValueError(f'{label} 不能小于 {minimum:g}')
    return number


def require_int(value, label, minimum=0):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f'{label} 必须是大于等于 {minimum} 的整数')
    return value

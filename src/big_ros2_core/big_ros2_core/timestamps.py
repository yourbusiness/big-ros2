"""报告里机器可读时间戳的唯一出处：点位 timestamp 与充电 finished_at 同格式。"""
from datetime import datetime, timezone


def utc_timestamp() -> str:
    """UTC、带时区、微秒精度的 ISO 8601 字符串。"""
    return datetime.now(timezone.utc).isoformat()

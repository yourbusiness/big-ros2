from datetime import datetime, timezone

from big_ros2_core.timestamps import utc_timestamp


def test_utc_timestamp_is_a_parseable_utc_instant():
    before = datetime.now(timezone.utc)
    value = utc_timestamp()
    after = datetime.now(timezone.utc)
    parsed = datetime.fromisoformat(value)
    assert parsed.tzinfo == timezone.utc
    assert before <= parsed <= after

"""引擎写进报告里的标记与时间取自哪里（从 test_engine.py 拆出，保持单文件不超过 500 行）：
recharge.simulated 跟随电池 provider；点位 timestamp 为 UTC ISO。"""
from datetime import datetime, timezone

from big_ros2_core.task_config import LowBatteryPolicy
from test_engine import build_engine, events, make_task, waypoint


def test_recharge_simulated_flag_follows_the_battery_provider(tmp_path):
    task = make_task(
        [waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0, threshold_percent=20.0))

    class MeasuredBattery:        # 读数是实测的：simulated 取自 provider，不看别处
        simulated = False

        def sample(self, waypoint):
            return 15.0

    engine, reporter = build_engine(tmp_path, task, battery=MeasuredBattery())
    assert engine.run() == 'succeeded'
    assert engine.summary['recharge']['simulated'] is False
    battery_low = next(e for e in events(reporter) if e['event'] == 'battery_low')
    assert battery_low['simulated'] is False


def test_point_timestamps_are_utc_for_visit_only_and_condition_only_points(tmp_path):
    """同一个 summary.json 里，点位 timestamp 不能因为动作不同而是两种格式。"""
    for run_id, actions in (('run_1', ()), ('run_2', ('check_conditions',))):
        task = make_task([waypoint('pt_01', actions=actions)])
        engine, _ = build_engine(tmp_path, task, run_id=run_id)
        assert engine.run() == 'succeeded'
        stamp = datetime.fromisoformat(engine.summary['points'][0]['timestamp'])
        assert stamp.tzinfo == timezone.utc, actions

"""Patrol ROS node: wires site configuration, providers, and engine."""
import argparse
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path

import rclpy
import rclpy.utilities
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from big_ros2_core.errors import ConfigError
from big_ros2_core.paths import resolve_workspace_root
from big_ros2_core.site_config import load_site_and_profile
from big_ros2_payload.providers import build_payload
from big_ros2_ros.nav2_client import Nav2NavigateToPose
from big_ros2_ros.topic_sampler import TopicSampler

from .engine import PatrolEngine
from .reporting import (
    EVENT_TOPIC,
    RunReporter,
    format_charging_line,
    format_event,
    format_point_line,
    format_recharge_line,
    new_run_id,
)

SHUTDOWN_TIMEOUT_S = 30.0
COMPLETED_STATUSES = ('succeeded', 'completed_with_skips')
EXIT_OK, EXIT_ERROR, EXIT_INTERRUPTED = 0, 1, 130


def resolve_output_dir(explicit=''):
    """Resolve the patrol_results parent directory from ROS parameter/env."""
    workspace = resolve_workspace_root()
    if explicit:
        path = Path(explicit)
        if not path.is_absolute():
            path = workspace / path
        return str(path)
    root = os.environ.get('BIG_ROS2_OUTPUT_ROOT') or str(workspace)
    return str(Path(root) / 'patrol_results')


class PatrolClient(Node):
    def __init__(self, site, action_name='navigate_to_pose'):
        super().__init__('big_patrol_client')
        self.declare_parameter('output_dir', '')
        self.site = site
        task = site.require_task()
        self._stop_requested = False
        self._finished = False
        output_override = self.get_parameter('output_dir').value or ''
        self._event_pub = self.create_publisher(String, EVENT_TOPIC, 10)
        self.sampler = TopicSampler(self, site.profile)
        self.nav = Nav2NavigateToPose(self, action_name)
        bundle = build_payload(site.profile, site, task, self.sampler)
        self.reporter = RunReporter(
            resolve_output_dir(output_override), new_run_id(),
            site=site.site_name, task=task.name)
        self.engine = PatrolEngine(
            task=task, profile=site.profile, site=site, nav=self.nav,
            sampler=self.sampler, capture=bundle.capture,
            measurements=bundle.measurements, battery=bundle.battery,
            charging=bundle.charging, reporter=self.reporter,
            event_sink=self._sink_event, clock=time.monotonic,
            interrupted=self._interrupted,
            interrupt_reason=self._interrupt_reason)

    def _interrupted(self):
        return self._stop_requested or not self.context.ok()

    def _interrupt_reason(self):
        if self._stop_requested:
            return '收到停止请求'
        return 'ROS 上下文已关闭'

    def _sink_event(self, record):
        log = self.get_logger()
        if record.get('traceback'):
            # run_failed 带完整 traceback：records.jsonl 里有一份，终端日志也留一份
            log.error(record['traceback'])
        if record['event'].endswith(('_failed', '_skipped')):
            log.warning(format_event(record))
        else:
            log.info(format_event(record))
        try:
            self._event_pub.publish(
                String(data=json.dumps(record, ensure_ascii=False)))
        except Exception as exc:
            log.warning(f'发布巡检事件失败：{type(exc).__name__}: {exc}')

    def request_stop(self):
        self._stop_requested = True
        self.nav.cancel()

    def _print_summary(self, summary):
        counts = summary['counts']
        lines = ['---------------- 巡检结果 ----------------',
                 f"站点：{summary.get('site')}；任务：{summary.get('task')}",
                 f"点位：{counts['total']} 个，成功 {counts['succeeded']} 个，"
                 f"跳过 {counts['skipped']} 个"]
        lines += [format_point_line(point) for point in summary['points']]
        recharge_line = format_recharge_line(summary.get('recharge'))
        if recharge_line:
            lines.append(recharge_line)
        lines.append(format_charging_line(summary['charging']))
        lines.append(f'结果目录：{self.reporter.run_dir}')
        lines.append('  照片在 images/，逐条事件在 records.jsonl，总结在 summary.json')
        lines.append(f"巡检结束：{summary['status']}")
        print('\n'.join(lines), flush=True)

    def run_mission(self):
        if self._finished:
            raise RuntimeError('run_mission() 只能执行一次')
        self._finished = True
        status = self.engine.run()
        self._print_summary(self.engine.summary)
        return status


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Configurable patrol client')
    parser.add_argument('--site', default=None,
                        help='Site id or site.yaml path (default: BIG_ROS2_SITE)')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def build_patrol_client(site_ref=None, action_name='navigate_to_pose'):
    site = load_site_and_profile(site_ref)
    site.profile.require('navigation')
    site.profile.require('patrol')
    site.require_task()
    site.require_map_file()
    return PatrolClient(site, action_name=action_name)


class StopFlag:
    """First SIGINT requests graceful stop; second restores default action."""

    def __init__(self):
        self.set = False

    def handle(self, signum, frame):
        if self.set:
            signal.signal(signal.SIGINT, signal.SIG_DFL)
            os.kill(os.getpid(), signal.SIGINT)
        self.set = True


def _spin_until(executor, done, stop):
    while not done():
        try:
            executor.spin_once(timeout_sec=0.1)
        except Exception:
            if not stop.set:
                raise
            return


def run(argv=None):
    args = parse_args(argv)
    site_ref = args.site or os.environ.get('BIG_ROS2_SITE')
    try:
        node = build_patrol_client(site_ref)
    except (ConfigError, OSError) as exc:
        print(f'巡检没有启动：{exc}', file=sys.stderr)
        return 'failed'

    stop = StopFlag()
    signal.signal(signal.SIGINT, stop.handle)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    outcome = []
    worker = threading.Thread(
        target=lambda: outcome.append(node.run_mission()), daemon=True)
    worker.start()
    try:
        _spin_until(executor, lambda: stop.set or not worker.is_alive(), stop)
        if stop.set:
            print('\n收到 Ctrl-C：取消当前导航，保存已有记录…', flush=True)
    except ExternalShutdownException:
        print('\nROS 已关闭：停止巡检，保存已有记录…', flush=True)
    finally:
        node.request_stop()
        deadline = time.monotonic() + SHUTDOWN_TIMEOUT_S
        while worker.is_alive() and time.monotonic() < deadline:
            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception as exc:
                print(f'收尾时执行器出错：{type(exc).__name__}: {exc}',
                      file=sys.stderr)
                worker.join(timeout=SHUTDOWN_TIMEOUT_S)
                break
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
    if not outcome:
        print('巡检线程没有正常结束，结果不完整', file=sys.stderr)
        return 'failed'
    return outcome[0]


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    status = 'failed'
    try:
        status = run()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    if status == 'interrupted':
        return EXIT_INTERRUPTED
    return EXIT_OK if status in COMPLETED_STATUSES else EXIT_ERROR


if __name__ == '__main__':
    sys.exit(main())

"""Pure patrol engine: state machine without ROS imports."""
import time
import traceback

from big_ros2_core.timestamps import utc_timestamp
from big_ros2_payload.conditions import evaluate_conditions

from .reporting import wall_time


class PatrolEngine:
    def __init__(self, task, profile, site, nav, sampler, capture,
                 measurements, battery, charging, reporter, event_sink,
                 clock, interrupted, interrupt_reason=None):
        self.task = task
        self.profile = profile
        self.site = site
        self.nav = nav
        self.sampler = sampler
        self.capture = capture
        self.measurements = measurements
        self.battery = battery
        self.charging = charging
        self.reporter = reporter
        self.event_sink = event_sink
        self.clock = clock
        self.interrupted = interrupted
        self.interrupt_reason = interrupt_reason or (lambda: '收到停止请求')
        self._charging = {'status': 'not_started', 'battery_percent': None}
        self._recharge = None
        self._finished = False
        self.summary = None

    # ---------- shared helpers ----------
    def _emit(self, event, point=None, attempt=0, **fields):
        record = self.reporter.emit(event, point, attempt, **fields)
        if self.event_sink is not None:
            self.event_sink(record)
        return record

    def _wait_until(self, predicate, timeout_s):
        deadline = self.clock() + timeout_s
        while not predicate():
            if self.interrupted():
                return False
            remaining = deadline - self.clock()
            if remaining <= 0:
                return False
            time.sleep(min(0.05, remaining))
        return True

    def _stable(self):
        linear = self.sampler.linear_speed()
        angular = self.sampler.angular_speed()
        if linear is None or angular is None:
            return False
        capture = self.task.policy.capture
        return (abs(linear) <= capture.stable_linear_speed_mps
                and abs(angular) <= capture.stable_angular_speed_rps)

    def _interrupted(self):
        return bool(self.interrupted())

    def _points_status(self):
        return ('completed_with_skips' if self.reporter.counts()['skipped']
                else 'succeeded')

    def _mark_interrupted(self):
        self._emit('run_interrupted', reason=self.interrupt_reason())
        if self._charging.get('status') == 'charging':
            self._charging['status'] = 'interrupted'
        if (self._recharge is not None
                and self._recharge.get('status') in ('returning', 'charging')):
            self._recharge['status'] = 'interrupted'
        return 'interrupted'

    def _skip(self, waypoint, reason):
        self.reporter.add_point_result({
            'name': waypoint.name, 'device': waypoint.device, 'status': 'skipped',
            'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
            'reason': reason, 'photo': None, 'measurements': None,
        })
        self._emit('point_skipped', waypoint.name, reason=reason)

    def _base_result(self, waypoint):
        return {
            'name': waypoint.name, 'device': waypoint.device,
            'status': 'succeeded',
            'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
        }

    # ---------- inspection ----------
    def _inspect(self, waypoint):
        actions = tuple(waypoint.actions)
        policy = self.task.policy
        capture_policy = policy.capture
        retry = policy.retry

        if not actions:
            pose_lookup = self.sampler.lookup_pose(
                self.task.frame_id, self.profile.frames.base)
            if pose_lookup.pose is None:
                self._skip(waypoint, f'读取机器人位姿失败：{pose_lookup.error}')
                return
            result = self._base_result(waypoint)
            result.update({
                'actual_pose': pose_lookup.pose, 'timestamp': utc_timestamp(),
                'photo': None, 'measurements': None,
                'exposure_gain': 1.0, 'effective_lux': None,
                'condition_adjustments': [],
            })
            self.reporter.add_point_result(result)
            self._emit('point_visited', waypoint.name)
            return

        gain = 1.0
        adjustments = []
        reason = '未知错误'
        for attempt in range(1, retry.max_retries + 2):
            if self._interrupted():
                return
            if 'check_conditions' in actions or 'capture' in actions:
                self._wait_until(self._stable, capture_policy.settle_timeout_s)
                if self._interrupted():
                    return
                if ('capture' in actions
                        or 'image_fresh' in capture_policy.conditions):
                    self._wait_until(
                        lambda: self.sampler.image_fresh(
                            capture_policy.image_timeout_s),
                        capture_policy.image_timeout_s)
                    if self._interrupted():
                        return

            result = None
            if 'check_conditions' in actions:
                sample = self.capture.sample_conditions(
                    waypoint, gain, self.sampler,
                    self.measurements.lookup(waypoint))
                result = evaluate_conditions(sample, capture_policy)
                if not result.ok:
                    reason = result.reason
                    effective = (round(result.effective_lux, 1)
                                 if result.effective_lux is not None else None)
                    self._emit('condition_failed', waypoint.name, attempt,
                               reason=reason, effective_lux=effective,
                               exposure_gain=gain)
                    if attempt > retry.max_retries:
                        break
                    if result.next_gain is not None:
                        previous, gain = gain, result.next_gain
                        adjustments.append(result.reason)
                        self._emit('condition_adjusted', waypoint.name, attempt,
                                   previous_gain=previous, exposure_gain=gain)
                    continue
                if 'capture' not in actions:
                    pose_lookup = self.sampler.lookup_pose(
                        self.task.frame_id, self.profile.frames.base)
                    if pose_lookup.pose is None:
                        reason = f'读取机器人位姿失败：{pose_lookup.error}'
                        self._emit('pose_failed', waypoint.name, attempt,
                                   reason=reason)
                        if attempt <= retry.max_retries:
                            continue
                        break
                    point = self._base_result(waypoint)
                    effective = (round(result.effective_lux, 1)
                                 if result.effective_lux is not None else None)
                    point.update({
                        'actual_pose': pose_lookup.pose, 'timestamp': utc_timestamp(),
                        'photo': None, 'measurements': None,
                        'exposure_gain': gain, 'effective_lux': effective,
                        'condition_adjustments': adjustments,
                    })
                    self.reporter.add_point_result(point)
                    self._emit('conditions_passed', waypoint.name, attempt,
                               effective_lux=effective, exposure_gain=gain)
                    return

            if 'capture' in actions:
                measurement_fields = self.measurements.report_fields(
                    waypoint, self.reporter.run_id)
                capture_result = self.capture.capture(
                    waypoint, gain, self.sampler, measurement_fields,
                    self.reporter.run_dir)
                if capture_result.ok:
                    effective = None
                    if ('check_conditions' in actions and result is not None
                            and result.effective_lux is not None):
                        effective = round(result.effective_lux, 1)
                    point = self._base_result(waypoint)
                    point.update({
                        'actual_pose': capture_result.actual_pose,
                        'timestamp': capture_result.timestamp,
                        'photo': capture_result.photo,
                        'measurements': measurement_fields,
                        'exposure_gain': gain,
                        'effective_lux': effective,
                        'condition_adjustments': (
                            adjustments if 'check_conditions' in actions else []),
                    })
                    self.reporter.add_point_result(point)
                    self._emit('photo_saved', waypoint.name, attempt,
                               photo=point['photo'], exposure_gain=gain,
                               effective_lux=effective, pose=point['actual_pose'],
                               measurements=measurement_fields)
                    return
                reason = capture_result.error or '未知拍照错误'
                self._emit('capture_failed', waypoint.name, attempt,
                           reason=reason)
                if attempt <= retry.max_retries:
                    continue
                break

        if self._interrupted():
            return
        self._skip(waypoint, reason)

    # ---------- low battery recharge ----------
    def _handle_low_battery(self, index, total, reading):
        low = self.task.policy.low_battery
        retry = self.task.policy.retry
        charger = self.task.charging_point
        if self._interrupted():
            return self._mark_interrupted()
        remaining = [w.name for w in self.task.waypoints[index:]]
        next_waypoint = remaining[0] if remaining else None
        completed = [
            {'name': result['name'], 'status': result['status'],
             'photo': result.get('photo')}
            for result in self.reporter.point_results
        ]
        progress = {
            'run_id': self.reporter.run_id,
            'reason': 'low_battery',
            'phase': 'recharging',
            'updated_at': wall_time(),
            'triggered_after': low.after_waypoint,
            'battery_percent': reading,
            'threshold_percent': low.threshold_percent,
            'total': total,
            'completed': completed,
            'remaining': remaining,
            'next_waypoint': next_waypoint,
            'charging_point': charger.name,
        }
        simulated = bool(self.battery.simulated)
        self._emit('battery_low', low.after_waypoint,
                   battery_percent=reading,
                   threshold_percent=low.threshold_percent, simulated=simulated)
        self.reporter.write_progress(progress)
        self._emit('progress_saved', low.after_waypoint, file='progress.json',
                   completed=len(completed), total=total,
                   remaining=len(remaining), next_waypoint=next_waypoint)
        recharge = {
            'reason': 'low_battery',
            'triggered_after': low.after_waypoint,
            'triggered_at': wall_time(),
            'battery_percent': reading,
            'threshold_percent': low.threshold_percent,
            'status': 'returning',
            'charging': None,
            'next_waypoint': next_waypoint,
            'remaining': remaining,
            'progress_file': 'progress.json',
            'simulated': simulated,
        }
        self._recharge = recharge
        self._emit('recharge_started', charger.name, reason='low_battery')
        arrived, reason = self.nav.go_to(
            charger, self.task.frame_id, retry.max_retries,
            retry.navigation_timeout_s, retry.server_wait_timeout_s,
            self._emit, self.interrupted)
        if self._interrupted():
            return self._mark_interrupted()
        if not arrived:
            recharge.update(status='not_reached', reason=reason)
            self._emit('recharge_failed', charger.name, reason=reason)
            return 'recharge_failed'
        self._emit('recharge_succeeded', charger.name)
        recharge['status'] = 'charging'
        recharge_charging = {}
        recharge['charging'] = recharge_charging
        outcome = self.charging.charge(
            charger, self.task.policy.charging.duration_s, recharge_charging,
            reading, self._emit, self.interrupted, reason='low_battery')
        if outcome == 'charged':
            recharge['status'] = 'charged'
            resumed_at = wall_time()
            progress.update(phase='resumed', updated_at=resumed_at,
                            battery_percent=100.0, resumed_at=resumed_at)
            self.reporter.write_progress(progress)
            self._emit('resume_started', next_waypoint, index=index + 1,
                       total=total, remaining=len(remaining),
                       battery_percent=100.0)
            return None
        if outcome == 'manual':
            recharge['status'] = 'manual'
            recharge['charging'] = {
                'status': 'manual', 'battery_percent': None, 'simulated': False}
            progress.update(phase='recharge_manual', updated_at=wall_time())
            self.reporter.write_progress(progress)
            self._emit('recharge_failed', charger.name,
                       reason='manual charging required')
            return 'recharge_failed'
        recharge['status'] = 'interrupted'
        return self._mark_interrupted()

    # ---------- final return and charge ----------
    def _return_and_charge(self):
        if self._interrupted():
            return self._mark_interrupted()
        retry = self.task.policy.retry
        charger = self.task.charging_point
        if charger is None:
            self._charging = {'status': 'skipped', 'battery_percent': None}
            return self._points_status()
        self._emit('return_started', charger.name)
        arrived, reason = self.nav.go_to(
            charger, self.task.frame_id, retry.max_retries,
            retry.navigation_timeout_s, retry.server_wait_timeout_s,
            self._emit, self.interrupted)
        if self._interrupted():
            return self._mark_interrupted()
        if not arrived:
            self._charging = {
                'status': 'not_reached', 'battery_percent': None, 'reason': reason}
            self._emit('return_failed', charger.name, reason=reason)
            return 'charge_failed'
        self._emit('return_succeeded', charger.name)
        outcome = self.charging.charge(
            charger, self.task.policy.charging.duration_s, self._charging,
            self.task.policy.charging.initial_percent,
            self._emit, self.interrupted, reason='')
        if outcome == 'charged':
            self._charging.update(status='charged', battery_percent=100.0)
            return self._points_status()
        if outcome == 'manual':
            self._charging = {
                'status': 'manual', 'battery_percent': None, 'simulated': False}
            self._emit('charging_manual_required', charger.name,
                       battery_percent=None, simulated=False)
            return self._points_status()
        self._charging['status'] = 'interrupted'
        return self._mark_interrupted()

    # ---------- main flow ----------
    def _execute(self):
        retry = self.task.policy.retry
        if not self._wait_until(self.nav.server_ready,
                                retry.server_wait_timeout_s):
            if self._interrupted():
                return self._mark_interrupted()
            reason = (f'等待 /navigate_to_pose 超时'
                      f'（{retry.server_wait_timeout_s:g} s）：Nav2 没有起来')
            self._emit('run_failed', reason=reason)
            return 'failed'
        total = len(self.task.waypoints)
        low_battery = self.task.policy.low_battery
        for index, waypoint in enumerate(self.task.waypoints, start=1):
            if self._interrupted():
                return self._mark_interrupted()
            self._emit('point_started', waypoint.name, index=index, total=total,
                       device=waypoint.device)
            arrived, reason = self.nav.go_to(
                waypoint, self.task.frame_id, retry.max_retries,
                retry.navigation_timeout_s, retry.server_wait_timeout_s,
                self._emit, self.interrupted)
            if self._interrupted():
                return self._mark_interrupted()
            if arrived:
                self._inspect(waypoint)
                if self._interrupted():
                    return self._mark_interrupted()
            else:
                self._skip(waypoint, reason)
            if low_battery is not None and waypoint.name == low_battery.after_waypoint:
                reading = self.battery.sample(waypoint)
                if reading is None:
                    self._emit('battery_unsupported', waypoint.name,
                               reason='未收到有效电量读数')
                elif reading < low_battery.threshold_percent:
                    status = self._handle_low_battery(index, total, reading)
                    if status is not None:
                        return status
        return self._return_and_charge()

    def run(self):
        if self._finished:
            raise RuntimeError('run() 只能执行一次')
        self._finished = True
        charger = self.task.charging_point
        self._emit('run_started', total=len(self.task.waypoints),
                   charging_point=charger.name if charger else None,
                   output_dir=str(self.reporter.run_dir))
        try:
            status = self._execute()
        except Exception as exc:  # 引擎边界：异常写进记录并保留 traceback，巡检以 failed 收尾
            self._emit('run_failed', reason=f'{type(exc).__name__}: {exc}',
                       traceback=traceback.format_exc())
            status = 'failed'
        self._emit('run_finished', status=status,
                   counts=self.reporter.counts(),
                   charging=self._charging['status'])
        self.summary = self.reporter.finish(
            status, self._charging, self._recharge)
        return status

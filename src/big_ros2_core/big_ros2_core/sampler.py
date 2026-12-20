from dataclasses import dataclass
from typing import Protocol

# 里程计多久没有新数据就算断流：至少 ODOM_STALE_MIN_S 秒，且不少于 profile 声明最小频率的
# ODOM_STALE_PERIODS 个周期。TopicSampler 的速度快照和 route_driver 的停车判定共用这一条规则。
ODOM_STALE_MIN_S = 1.0
ODOM_STALE_PERIODS = 3.0


def odom_stale_after_s(odom_min_rate_hz: float) -> float:
    return max(ODOM_STALE_MIN_S, ODOM_STALE_PERIODS / float(odom_min_rate_hz))


@dataclass(frozen=True)
class PoseLookup:
    pose: dict | None
    error: str | None = None


class Sampler(Protocol):
    def linear_speed(self) -> float | None: ...
    def angular_speed(self) -> float | None: ...
    def image_fresh(self, timeout_s: float) -> bool: ...
    def image_age(self) -> float | None: ...
    def latest_image(self): ...
    def battery_percent(self) -> float | None: ...
    def lookup_pose(self, map_frame: str, base_frame: str,
                    timeout_s: float = 3.0) -> PoseLookup: ...

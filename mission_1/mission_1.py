#!/usr/bin/env python3

from __future__ import annotations

import time
import math
import sys
from pathlib import Path

SRC_ROOT = Path(__file__).resolve().parents[2]
if str(SRC_ROOT) not in sys.path:
    sys.path.insert(0, str(SRC_ROOT))

from mission_api import Mission, MissionResult, run_standalone  # noqa: E402


class Mission1(Mission):
    MISSION = 1

    def __init__(self) -> None:
        super().__init__()

    def run(self) -> MissionResult:
        self.begin_mission(1)
        goal = self.params.get("goal") or self.m1_goal
        self.log(f"[mission 1] goal {goal}")
        # TODO: Implement navigation to goal.
        # 목표 좌표에서 x, y를 가져온다.
        if goal is None or len(goal) < 2:
            raise RuntimeError(f"goal must contain [x, y], got {goal}")

        gx = float(goal[0])
        gy = float(goal[1])

        # 최대 180초 동안 목표를 향해 이동한다.
        deadline = time.monotonic() + 180.0

        try:
            while time.monotonic() < deadline:
                # map 기준 골반의 x, y, yaw를 읽는다.
                pose = self.pose(timeout=0.5)

                if pose is None:
                    self.stop()
                    self.log("[mission 1] 위치 추정을 기다리는 중")
                    time.sleep(0.1)
                    continue

                x, y, yaw = pose

                # 현재 위치와 목표 위치의 차이.
                dx = gx - x
                dy = gy - y
                distance = math.hypot(dx, dy)

                self.log(
                    f"[mission 1] pose=({x:.2f}, {y:.2f}), "
                    f"distance={distance:.2f} m"
                )

                # 추정 위치가 목표 0.35 m 이내면 종료한다.
                if distance < 0.35:
                    return self.result(
                        x=x,
                        y=y,
                        distance=distance,
                    )

                # 목표 방향과 현재 방향의 차이를 계산한다.
                target_yaw = math.atan2(dy, dx)
                yaw_error = math.atan2(
                    math.sin(target_yaw - yaw),
                    math.cos(target_yaw - yaw),
                )

                # 방향 차이가 크면 전진하지 않고 먼저 회전한다.
                if abs(yaw_error) > 0.45:
                    vx = 0.0
                else:
                    vx = min(0.3, 0.7 * distance)

                # 회전 속도가 -0.6 ~ 0.6 rad/s를 넘지 않게 한다.
                wz = max(-0.6, min(0.6, 1.2 * yaw_error))

                self.cmd_vel(vx=vx, wz=wz)
                time.sleep(0.1)

            self.log("[mission 1] 시간 초과")
            return self.result(timeout=True)

        finally:
            # 도착, 시간 초과, 오류 시 정지한다.
            self.stop()

if __name__ == "__main__":
    raise SystemExit(run_standalone(Mission1))
#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def yaw_from_quaternion(q):
    """쿼터니언에서 수평 방향 각도(yaw)를 구한다."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def compose(a, b):
    """2차원 좌표 변환 두 개를 연결한다: a → b."""
    ax, ay, ayaw = a
    bx, by, byaw = b

    c = math.cos(ayaw)
    s = math.sin(ayaw)

    return (
        ax + c * bx - s * by,
        ay + s * bx + c * by,
        math.atan2(math.sin(ayaw + byaw), math.cos(ayaw + byaw)),
    )


def inverse(pose):
    """2차원 좌표 변환의 방향을 반대로 바꾼다."""
    x, y, yaw = pose
    c = math.cos(yaw)
    s = math.sin(yaw)

    return (
        -c * x - s * y,
        s * x - c * y,
        -yaw,
    )


def to_pose2d(transform):
    """TF 메시지에서 x, y, yaw를 꺼낸다."""
    return (
        transform.translation.x,
        transform.translation.y,
        yaw_from_quaternion(transform.rotation),
    )


class LocalizationNode(Node):
    def __init__(self):
        super().__init__("world_localization")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # 공지된 G1 초기 골반 위치와 방향.
        # 로봇이 처음 위치에서 정지한 상태로 초기화해야 한다.
        self.start_pelvis = (16.0, 11.0, 0.0)

        # map → camera_init 관계. 첫 유효 데이터에서 계산한다.
        self.map_to_camera_init = None
        self.respawned = False

        self.create_subscription(
            Empty,
            "/g1/respawned",
            self.on_respawn,
            10,
        )
        self.create_timer(0.05, self.update_pose)

        self.get_logger().info(
            "SLAM과 센서 TF를 기다리는 중. 초기화 전에는 G1을 움직이지 마세요."
        )

    def on_respawn(self, msg):
        # 리스폰은 SLAM 기준 위치와 실제 위치의 관계를 바꾸므로
        # 기존 추정값을 계속 발행하지 않는다.
        self.respawned = True
        self.get_logger().error(
            "G1 리스폰 감지: 위치 발행을 중단합니다. "
            "SLAM과 위치 추정을 다시 시작해야 합니다."
        )

    def update_pose(self):
        if self.respawned:
            return

        try:
            # SLAM이 추정한 camera_init → LiDAR 위치.
            slam_tf = self.tf_buffer.lookup_transform(
                "camera_init",
                "aft_mapped",
                Time(),
            )

            # SLAM 데이터와 같은 시각의 골반 → 실제 LiDAR 관계.
            stamp = Time.from_msg(slam_tf.header.stamp)
            sensor_tf = self.tf_buffer.lookup_transform(
                "pelvis",
                "lidar_link",
                stamp,
            )
        except Exception:
            # TF가 아직 도착하지 않았거나 해당 시각의 TF가 없으면
            # 다음 주기에 다시 시도한다.
            return

        camera_to_lidar = to_pose2d(slam_tf.transform)
        pelvis_to_lidar = to_pose2d(sensor_tf.transform)

        if self.map_to_camera_init is None:
            # 시작할 때 월드 기준 LiDAR 위치를 계산한다.
            map_to_lidar_start = compose(
                self.start_pelvis,
                pelvis_to_lidar,
            )

            # 월드(map)와 SLAM 시작 프레임을 연결한다.
            self.map_to_camera_init = compose(
                map_to_lidar_start,
                inverse(camera_to_lidar),
            )

            self.get_logger().info("초기화 완료: 월드 좌표 추정 시작")

        # 월드 기준 LiDAR 위치 → 월드 기준 골반 위치.
        map_to_lidar = compose(
            self.map_to_camera_init,
            camera_to_lidar,
        )
        x, y, yaw = compose(
            map_to_lidar,
            inverse(pelvis_to_lidar),
        )

        result = TransformStamped()
        result.header.stamp = slam_tf.header.stamp
        result.header.frame_id = "map"
        result.child_frame_id = "pelvis"

        result.transform.translation.x = x
        result.transform.translation.y = y
        result.transform.translation.z = 0.0

        result.transform.rotation.z = math.sin(yaw / 2.0)
        result.transform.rotation.w = math.cos(yaw / 2.0)

        self.tf_broadcaster.sendTransform(result)


def main():
    rclpy.init()
    node = LocalizationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
import csv
from datetime import datetime
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped


def get_quaternion_from_euler(roll, pitch, yaw):
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    return [qx, qy, qz, qw]

def get_euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return roll, pitch, yaw

def print_final_pose(pose_msg):
    if not pose_msg:
        return
    pos = pose_msg.pose.position
    ori = pose_msg.pose.orientation
    roll_rad, pitch_rad, yaw_rad = get_euler_from_quaternion(ori.x, ori.y, ori.z, ori.w)
    yaw_deg = math.degrees(yaw_rad)
    
    print("-" * 50)
    print(f"📍 최종 위치: X = {pos.x:.3f} m, Y = {pos.y:.3f} m")
    print(f"🧭 최종 바라보는 방향 (Heading): {yaw_deg:.1f}°")
    print("-" * 50)

def create_pose(navigator, x, y, yaw_deg):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    q = get_quaternion_from_euler(0, 0, math.radians(yaw_deg))
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose

def capture_after_arrival(nav, topic, bridge, path, timeout):
    """도착 후 구독을 시작하고 새로 들어오는 프레임 한 장을 저장한다."""
    image = None
    captured_at = None

    def receive(msg):
        nonlocal image, captured_at
        if image is None:
            image = msg
            captured_at = datetime.now().astimezone().isoformat(timespec="milliseconds")

    subscription = nav.create_subscription(Image, topic, receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + timeout
        while image is None and rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(nav, timeout_sec=min(remaining, 0.2))
    finally:
        nav.destroy_subscription(subscription)

    if image is None:
        return "", "", f"카메라 수신 시간 초과 ({topic})"

    stamp = image.header.stamp
    frame_time = f"{stamp.sec}.{stamp.nanosec:09d}"
    try:
        pixels = bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        if not cv2.imwrite(str(path), pixels):
            return captured_at, frame_time, "PNG 저장 실패"
    except (CvBridgeError, cv2.error, OSError) as error:
        return captured_at, frame_time, str(error)
    return captured_at, frame_time, ""


def main():
    rclpy.init()
    nav = BasicNavigator()
    try:
        camera_topic = nav.declare_parameter(
            "camera_topic", "/front_stereo_camera/left/image_raw"
        ).value
        output_root = Path(nav.declare_parameter(
            "photo_dir", "patrol_photos"
        ).value).expanduser()
        photo_timeout = nav.declare_parameter("photo_timeout", 8.0).value
        if not math.isfinite(photo_timeout) or photo_timeout <= 0:
            raise ValueError("photo_timeout은 양수여야 합니다.")

        run_id = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        output_dir = output_root / run_id
        output_dir.mkdir(parents=True)
        bridge = CvBridge()
        print(f"사진과 기록 저장 위치: {output_dir}")

        nav.setInitialPose(create_pose(nav, -6.0, -1.0, 180.0))
        nav.waitUntilNav2Active()
        waypoints = [(2.6, 1.0, 6.2), (-4.3, 10.5, 0.0), (-5.3, 0.7, 0.0)]
        had_photo_error = False

        with (output_dir / "arrivals.csv").open("w", newline="", encoding="utf-8") as log:
            writer = csv.writer(log)
            writer.writerow([
                "waypoint", "goal_x_m", "goal_y_m", "goal_yaw_deg", "arrived_at",
                "captured_at", "camera_stamp_ros_sec", "photo", "status",
            ])
            log.flush()

            for index, (x, y, yaw) in enumerate(waypoints, start=1):
                print(f"경유지 {index}/{len(waypoints)} 이동 | x={x}, y={y}, yaw={yaw}")
                accepted = nav.goToPose(create_pose(nav, x, y, yaw))
                if accepted is False or not nav.goal_handle or not nav.goal_handle.accepted:
                    nav.get_logger().error(f"경유지 {index} 목표가 거절됐습니다.")
                    return 1

                last_pose = None
                while rclpy.ok() and not nav.isTaskComplete():
                    feedback = nav.getFeedback()
                    if feedback:
                        last_pose = feedback.current_pose

                if not rclpy.ok() or nav.getResult() != TaskResult.SUCCEEDED:
                    nav.get_logger().error(f"경유지 {index} 주행 실패 또는 취소")
                    return 1

                arrived_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
                photo = output_dir / f"waypoint_{index:02d}.png"
                captured_at, camera_stamp, error = capture_after_arrival(
                    nav, camera_topic, bridge, photo, photo_timeout
                )
                writer.writerow([
                    index, x, y, yaw, arrived_at, captured_at, camera_stamp,
                    photo.name if not error else "", error or "saved",
                ])
                log.flush()
                if error:
                    had_photo_error = True
                    nav.get_logger().warning(f"경유지 {index} 촬영 실패: {error}")
                else:
                    print(f"경유지 {index} 도착 {arrived_at} | 사진 {photo.name}")
                print_final_pose(last_pose)

        print(f"모든 경유지 주행 완료 | 기록: {output_dir / 'arrivals.csv'}")
        return int(had_photo_error)
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

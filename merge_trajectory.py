#!/usr/bin/env python3
import os
import sys
import time
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


class TrajectoryMerger(Node):
    def __init__(self, bag_path, output_topic):
        super().__init__('trajectory_merger')
        self.bag_path = bag_path
        self.pub = self.create_publisher(DisplayTrajectory, output_topic, 10)
        self.get_logger().info(f'合并后发布到话题: {output_topic}')

    def read_bag(self):
        storage_options = StorageOptions(uri=self.bag_path, storage_id='sqlite3')
        converter_options = ConverterOptions('', '')
        reader = SequentialReader()
        reader.open(storage_options, converter_options)

        topic_types = reader.get_all_topics_and_types()
        type_map = {t.name: t.type for t in topic_types}

        messages = []
        while reader.has_next():
            topic, data, t = reader.read_next()
            if 'display_planned_path' in topic:
                msg_type = get_message(type_map[topic])
                msg = deserialize_message(data, msg_type)
                messages.append((t, msg))

        # 按 bag 中的时间排序
        messages.sort(key=lambda x: x[0])
        return [m for _, m in messages]

    def merge_trajectories(self, messages):
        if not messages:
            return None

        merged = DisplayTrajectory()
        merged.trajectory_start = messages[0].trajectory_start
        merged.model_id = messages[0].model_id

        joint_names = None
        all_points = []
        time_offset = 0.0  # 累积时间偏移（秒）

        for msg in messages:
            if not msg.trajectory:
                continue
            traj = msg.trajectory[0]
            jt = traj.joint_trajectory
            if joint_names is None:
                joint_names = jt.joint_names

            if not jt.points:
                continue

            # 每条轨迹的起点时间戳（用于偏移）
            first_t = jt.points[0].time_from_start.sec + jt.points[0].time_from_start.nanosec * 1e-9
            for pt in jt.points:
                pt_t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
                new_t = time_offset + (pt_t - first_t)

                new_pt = JointTrajectoryPoint()
                new_pt.positions = list(pt.positions)
                new_pt.velocities = list(pt.velocities) if pt.velocities else []
                new_pt.accelerations = list(pt.accelerations) if pt.accelerations else []
                new_pt.effort = list(pt.effort) if pt.effort else []

                new_pt.time_from_start.sec = int(new_t)
                new_pt.time_from_start.nanosec = int((new_t - int(new_t)) * 1e9)
                all_points.append(new_pt)

            # 更新时间偏移：累加本条轨迹时长，并加 1 秒间隔
            last_t = jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9
            time_offset += (last_t - first_t) + 1.0

        # 构造合并轨迹
        merged_jt = JointTrajectory()
        merged_jt.joint_names = joint_names
        merged_jt.points = all_points

        merged_rt = RobotTrajectory()
        merged_rt.joint_trajectory = merged_jt

        merged.trajectory = [merged_rt]
        return merged

    def run(self):
        messages = self.read_bag()
        self.get_logger().info(f'从 bag 中读取到 {len(messages)} 条轨迹消息')
        merged = self.merge_trajectories(messages)
        if merged is None:
            self.get_logger().error('没有可用的轨迹')
            return

        n_points = len(merged.trajectory[0].joint_trajectory.points)
        total_time = 0.0
        if merged.trajectory[0].joint_trajectory.points:
            last = merged.trajectory[0].joint_trajectory.points[-1].time_from_start
            total_time = last.sec + last.nanosec * 1e-9
        self.get_logger().info(f'合并后轨迹: {n_points} 个点，总时长 {total_time:.2f} 秒')

        # 持续发布（每2秒发一次，方便 RViz 重新接收）
        while rclpy.ok():
            self.pub.publish(merged)
            self.get_logger().info('已发布合并轨迹，按 Ctrl+C 退出')
            time.sleep(2.0)


def main():
    if len(sys.argv) < 2:
        print('用法: python3 merge_trajectory.py <bag路径> [输出话题]')
        print('示例: python3 merge_trajectory.py ~/trajectory_bag /display_planned_path')
        sys.exit(1)

    bag_path = os.path.expanduser(sys.argv[1])
    output_topic = sys.argv[2] if len(sys.argv) > 2 else '/display_planned_path'

    rclpy.init()
    node = TrajectoryMerger(bag_path, output_topic)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

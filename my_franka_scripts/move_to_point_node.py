#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
import time
import math

# Action和消息导入
from moveit_msgs.action import MoveGroup
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from sensor_msgs.msg import JointState
from franka_msgs.msg import FrankaRobotState

# TF2导入
import tf2_ros
from tf2_ros import TransformException
import tf2_geometry_msgs
from scipy.spatial.transform import Rotation as R


class MoveItClientNode(Node):
    """
    MoveIt Action客户端节点的Python版本
    实现与C++版本相同的功能：向指定点移动机器人末端执行器
    """
    
    def __init__(self):
        super().__init__('move_to_point_node_py')
        
        # 创建MoveGroup Action客户端
        self._action_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )
        
        # 创建传感器数据订阅者
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        
        self.franka_state_sub = self.create_subscription(
            FrankaRobotState,
            '/franka_robot_state_broadcaster/robot_state',
            self.franka_state_callback,
            10
        )
        
        # 存储最新的传感器数据
        self.latest_joint_state = None
        self.latest_franka_state = None
        self.target_pose = None
        
        # 创建定时器，5秒后执行运动
        self.timer = self.create_timer(5.0, self.send_goal)
        
        self.get_logger().info("Move to Point Node (Python) 已启动")
    
    def joint_state_callback(self, msg):
        """关节状态回调函数"""
        self.latest_joint_state = msg
    
    def franka_state_callback(self, msg):
        """Franka状态回调函数"""
        self.latest_franka_state = msg
    
    def send_goal(self):
        """发送运动目标"""
        # 取消定时器，确保只执行一次
        self.timer.cancel()
        
        # 打印当前机器人位置
        self.print_current_robot_pose()
        
        # 等待Action服务器
        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Action服务器在10秒内未响应")
            rclpy.shutdown()
            return
        
        # 创建运动目标
        goal_msg = MoveGroup.Goal()
        request = goal_msg.request
        
        # 设置规划组和规划器参数
        request.group_name = "fr3_arm"
        request.planner_id = "RRTConnectkConfigDefault"
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 0.2
        request.max_acceleration_scaling_factor = 0.2
        
        # 设置起始状态为当前状态
        request.start_state.is_diff = True
        
        # 设置目标位姿
        target_pose = Pose()
        target_pose.position.x = 0.3  # 前方30cm
        target_pose.position.y = 0.2  # 右侧20cm
        target_pose.position.z = 0.4  # 高度40cm
        
        # 使用四元数设置姿态（末端朝下）
        rotation = R.from_euler('xyz', [-math.pi, 0.0, 0.0])  # roll=-π, pitch=0, yaw=0
        quaternion = rotation.as_quat()  # [x, y, z, w]
        target_pose.orientation.x = quaternion[0]
        target_pose.orientation.y = quaternion[1]
        target_pose.orientation.z = quaternion[2]
        target_pose.orientation.w = quaternion[3]
        
        # 存储目标位姿以便后续打印
        self.target_pose = target_pose
        
        # 打印目标位置信息
        self.print_target_pose()
        
        # 创建位置约束
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "fr3_link0"
        position_constraint.link_name = "fr3_hand_tcp"
        position_constraint.constraint_region.primitive_poses.append(target_pose)
        position_constraint.weight = 1.0
        
        # 创建姿态约束
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = "fr3_link0"
        orientation_constraint.link_name = "fr3_hand_tcp"
        orientation_constraint.orientation = target_pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.001
        orientation_constraint.absolute_y_axis_tolerance = 0.001
        orientation_constraint.absolute_z_axis_tolerance = 0.001
        orientation_constraint.weight = 1.0
        
        # 将约束添加到目标中
        constraints = Constraints()
        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)
        request.goal_constraints.append(constraints)
        
        self.get_logger().info("发送运动目标请求...")
        
        # 异步发送目标
        send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        """目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("目标被服务器拒绝")
            return
        
        self.get_logger().info("目标被服务器接受，等待结果...")
        
        # 等待结果
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)
    
    def feedback_callback(self, feedback_msg):
        """反馈回调"""
        feedback = feedback_msg.feedback
        self.get_logger().info(f"收到反馈: {feedback.state}")
    
    def get_result_callback(self, future):
        """结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("运动目标成功完成!")
            self.print_final_pose(result)
            
            # 等待传感器数据稳定，然后读取实时位置
            time.sleep(0.5)
            self.read_real_time_end_effector_pose()
            
        elif status == 5:  # ABORTED
            self.get_logger().error(f"运动目标被中止. 错误代码: {result.error_code.val}")
        elif status == 2:  # CANCELED
            self.get_logger().error("运动目标被取消")
        else:
            self.get_logger().error(f"未知结果代码: {status}")
        
        rclpy.shutdown()
    
    def print_current_robot_pose(self):
        """打印当前机器人位置"""
        self.get_logger().info("=== 当前机器人位置（运动前）===")
        
        # 等待传感器数据
        time.sleep(0.1)
        
        if self.latest_franka_state:
            current_pose = self.latest_franka_state.o_t_ee.pose
            self.get_logger().info(
                f"当前位置: x={current_pose.position.x:.3f}, "
                f"y={current_pose.position.y:.3f}, z={current_pose.position.z:.3f}"
            )
            
            # 转换四元数为欧拉角
            quaternion = [
                current_pose.orientation.x,
                current_pose.orientation.y,
                current_pose.orientation.z,
                current_pose.orientation.w
            ]
            rotation = R.from_quat(quaternion)
            roll, pitch, yaw = rotation.as_euler('xyz')
            
            self.get_logger().info(
                f"当前姿态 (欧拉角): roll={roll:.3f}, pitch={pitch:.3f}, yaw={yaw:.3f}"
            )
        else:
            self.get_logger().warn("无法获取当前机器人位置，传感器数据未就绪")
        
        self.get_logger().info("==========================================")
    
    def print_target_pose(self):
        """打印目标位姿信息"""
        self.get_logger().info("=== 目标位姿信息 ===")
        self.get_logger().info(
            f"目标位置: x={self.target_pose.position.x:.3f}, "
            f"y={self.target_pose.position.y:.3f}, z={self.target_pose.position.z:.3f}"
        )
        
        # 转换四元数为欧拉角
        quaternion = [
            self.target_pose.orientation.x,
            self.target_pose.orientation.y,
            self.target_pose.orientation.z,
            self.target_pose.orientation.w
        ]
        rotation = R.from_quat(quaternion)
        roll, pitch, yaw = rotation.as_euler('xyz')
        
        self.get_logger().info(
            f"目标姿态 (欧拉角): roll={roll:.3f}, pitch={pitch:.3f}, yaw={yaw:.3f}"
        )
        self.get_logger().info(
            f"目标姿态 (四元数): x={self.target_pose.orientation.x:.3f}, "
            f"y={self.target_pose.orientation.y:.3f}, z={self.target_pose.orientation.z:.3f}, "
            f"w={self.target_pose.orientation.w:.3f}"
        )
        self.get_logger().info("==================")
    
    def print_final_pose(self, result):
        """打印最终位姿信息"""
        self.get_logger().info("=== 运动执行结果 ===")
        
        if not result.planned_trajectory.joint_trajectory.points:
            self.get_logger().warn("轨迹为空，无法获取最终位姿")
            return
        
        self.get_logger().info("规划成功完成！")
        self.get_logger().info(f"规划时间: {result.planning_time:.3f} 秒")
        self.get_logger().info(f"错误代码: {result.error_code.val}")
        
        # 从关节轨迹获取最终关节位置
        joint_trajectory = result.planned_trajectory.joint_trajectory
        if joint_trajectory.points:
            final_point = joint_trajectory.points[-1]
            self.get_logger().info("=== 最终关节位置 ===")
            for i, joint_name in enumerate(joint_trajectory.joint_names):
                if i < len(final_point.positions):
                    self.get_logger().info(f"{joint_name}: {final_point.positions[i]:.4f} rad")
        
        # 检查多自由度路径
        if result.planned_trajectory.multi_dof_joint_trajectory.points:
            final_point = result.planned_trajectory.multi_dof_joint_trajectory.points[-1]
            if final_point.transforms:
                final_transform = final_point.transforms[0]
                
                self.get_logger().info("=== 预期最终位姿 (从轨迹) ===")
                self.get_logger().info(
                    f"最终位置: x={final_transform.translation.x:.3f}, "
                    f"y={final_transform.translation.y:.3f}, z={final_transform.translation.z:.3f}"
                )
                
                # 转换四元数为欧拉角
                quaternion = [
                    final_transform.rotation.x,
                    final_transform.rotation.y,
                    final_transform.rotation.z,
                    final_transform.rotation.w
                ]
                rotation = R.from_quat(quaternion)
                roll, pitch, yaw = rotation.as_euler('xyz')
                
                self.get_logger().info(
                    f"最终姿态 (欧拉角): roll={roll:.3f}, pitch={pitch:.3f}, yaw={yaw:.3f}"
                )
                self.get_logger().info(
                    f"最终姿态 (四元数): x={final_transform.rotation.x:.3f}, "
                    f"y={final_transform.rotation.y:.3f}, z={final_transform.rotation.z:.3f}, "
                    f"w={final_transform.rotation.w:.3f}"
                )
        else:
            self.get_logger().info("=== 位置精度分析 ===")
            self.get_logger().info("多自由度轨迹为空，无法直接获取末端位姿")
            self.get_logger().info("建议使用 TF2 或 MoveIt 的 getCurrentPose() 来获取实际末端位置")
        
        self.get_logger().info("================")
    
    def read_real_time_end_effector_pose(self):
        """读取实时末端执行器位姿"""
        self.get_logger().info("=== 实时传感器数据读取 ===")
        
        # 方法1: 通过Franka状态话题获取
        if self.latest_franka_state:
            self.get_logger().info("--- Franka 传感器实时数据 ---")
            
            # Franka状态中包含末端执行器位置
            ee_pose = self.latest_franka_state.o_t_ee.pose
            
            # 提取位置
            x = ee_pose.position.x
            y = ee_pose.position.y
            z = ee_pose.position.z
            
            self.get_logger().info(f"Franka传感器位置: x={x:.3f}, y={y:.3f}, z={z:.3f}")
            
            # 计算位置误差
            franka_pos_error = math.sqrt(
                (x - self.target_pose.position.x) ** 2 +
                (y - self.target_pose.position.y) ** 2 +
                (z - self.target_pose.position.z) ** 2
            )
            
            self.get_logger().info(f"Franka传感器位置误差: {franka_pos_error:.4f} m")
            self.get_logger().info(f"X轴误差: {x - self.target_pose.position.x:.4f} m")
            self.get_logger().info(f"Y轴误差: {y - self.target_pose.position.y:.4f} m")
            self.get_logger().info(f"Z轴误差: {z - self.target_pose.position.z:.4f} m")
            
            # 显示姿态信息
            self.get_logger().info("--- 姿态信息 ---")
            self.get_logger().info(
                f"实际姿态 (四元数): x={ee_pose.orientation.x:.3f}, y={ee_pose.orientation.y:.3f}, "
                f"z={ee_pose.orientation.z:.3f}, w={ee_pose.orientation.w:.3f}"
            )
            
            # 转换四元数为欧拉角
            quaternion = [
                ee_pose.orientation.x,
                ee_pose.orientation.y,
                ee_pose.orientation.z,
                ee_pose.orientation.w
            ]
            rotation = R.from_quat(quaternion)
            roll, pitch, yaw = rotation.as_euler('xyz')
            
            self.get_logger().info(
                f"实际姿态 (欧拉角): roll={roll:.3f}, pitch={pitch:.3f}, yaw={yaw:.3f}"
            )
            
            # 显示力/力矩传感器数据
            self.get_logger().info("--- 力/力矩传感器数据 ---")
            wrench = self.latest_franka_state.o_f_ext_hat_k.wrench
            self.get_logger().info(
                f"末端执行器力: Fx={wrench.force.x:.2f}, Fy={wrench.force.y:.2f}, "
                f"Fz={wrench.force.z:.2f} N"
            )
            self.get_logger().info(
                f"末端执行器力矩: Mx={wrench.torque.x:.3f}, My={wrench.torque.y:.3f}, "
                f"Mz={wrench.torque.z:.3f} Nm"
            )
        else:
            self.get_logger().warn("尚未接收到 Franka 状态数据")
        
        # 方法2: 通过关节状态话题
        if self.latest_joint_state:
            self.get_logger().info("--- 实时关节状态 ---")
            self.get_logger().info(
                f"最新关节状态时间戳: {self.latest_joint_state.header.stamp.sec}."
                f"{self.latest_joint_state.header.stamp.nanosec}"
            )
            
            self.get_logger().info("当前关节位置:")
            for i, name in enumerate(self.latest_joint_state.name):
                if i < len(self.latest_joint_state.position):
                    self.get_logger().info(f"{name}: {self.latest_joint_state.position[i]:.4f} rad")
        else:
            self.get_logger().warn("尚未接收到关节状态数据")
        
        self.get_logger().info("================")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    node = MoveItClientNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import time
import math

# Action和消息导入
from moveit_msgs.action import MoveGroup
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, WorkspaceParameters
from sensor_msgs.msg import JointState
from franka_msgs.msg import FrankaRobotState
from shape_msgs.msg import SolidPrimitive

# TF2导入
import tf2_ros
from tf2_ros import TransformException
import tf2_geometry_msgs
from scipy.spatial.transform import Rotation as R


class SimpleMoveItClientNode(Node):
    """
    简化版的MoveIt Action客户端节点的Python版本
    只使用基本的位置目标，不使用复杂约束
    """
    
    def __init__(self):
        super().__init__('simple_move_to_point_node_py')
        
        # 创建MoveGroup Action客户端
        self._action_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )
        
        # 创建传感器数据订阅者
        self.franka_state_sub = self.create_subscription(
            FrankaRobotState,
            '/franka_robot_state_broadcaster/robot_state',
            self.franka_state_callback,
            10
        )
        
        # 存储最新的传感器数据
        self.latest_franka_state = None
        self.target_pose = None
        self.task_completed = False  # 添加任务完成标志
        
        # 创建定时器，5秒后执行运动
        self.timer = self.create_timer(5.0, self.send_goal)
        
        self.get_logger().info("Simple Move to Point Node (Python) 已启动")
    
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
            self.task_completed = True  # 设置完成标志
            return
        
        # 创建运动目标
        goal_msg = MoveGroup.Goal()
        request = goal_msg.request
        
        # 基本设置
        request.group_name = "fr3_arm"
        request.planner_id = "RRTConnectkConfigDefault"
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        
        # 设置起始状态为当前状态
        request.start_state.is_diff = True
        
        # === 简化的目标设置 - 只设置位置目标，让MoveIt自己处理姿态 ===
        target_pose = Pose()
        
        # 设置一个相对安全和可达的位置
        target_pose.position.x = 0.3
        target_pose.position.y = -0.2
        target_pose.position.z = 0.5
        
        # 使用简单的姿态（末端朝下）
        rotation = R.from_euler('xyz', [-math.pi, 0.0, 0.0])
        quaternion = rotation.as_quat()  # [x, y, z, w]
        target_pose.orientation.x = quaternion[0]
        target_pose.orientation.y = quaternion[1]
        target_pose.orientation.z = quaternion[2]
        target_pose.orientation.w = quaternion[3]
        
        # 存储目标位姿
        self.target_pose = target_pose
        
        # 打印目标位置信息
        self.print_target_pose()
        
        # === 关键修改：使用简单的位置目标而不是复杂约束 ===
        # 方法1: 直接设置工作空间目标
        workspace_params = WorkspaceParameters()
        workspace_params.header.frame_id = "fr3_link0"
        workspace_params.min_corner.x = -0.8
        workspace_params.min_corner.y = -0.8
        workspace_params.min_corner.z = 0.0
        workspace_params.max_corner.x = 0.8
        workspace_params.max_corner.y = 0.8
        workspace_params.max_corner.z = 1.0
        request.workspace_parameters = workspace_params
        
        # 方法2: 使用位置和姿态约束，但使用更宽松的设置
        constraints = Constraints()
        
        # 位置约束
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "fr3_link0"
        position_constraint.link_name = "fr3_hand_tcp"
        
        # 创建一个球形区域约束而不是精确点
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.02]  # 2cm半径的球形区域
        
        position_constraint.constraint_region.primitives.append(sphere)
        position_constraint.constraint_region.primitive_poses.append(target_pose)
        position_constraint.weight = 1.0
        
        # 姿态约束 - 非常宽松
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = "fr3_link0"
        orientation_constraint.link_name = "fr3_hand_tcp"
        orientation_constraint.orientation = target_pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.5  # 很宽松的容差
        orientation_constraint.absolute_y_axis_tolerance = 0.5
        orientation_constraint.absolute_z_axis_tolerance = 0.5
        orientation_constraint.weight = 0.1  # 很低的权重
        
        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)
        request.goal_constraints.append(constraints)
        
        self.get_logger().info("发送简化版目标请求...")
        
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
            self.get_logger().info("简化版目标执行成功!")
            
            # 等待传感器数据稳定，然后读取实时位置
            time.sleep(0.5)
            self.read_real_time_end_effector_pose()
            
        elif status == 5:  # ABORTED
            self.get_logger().error(f"运动目标被中止. 错误代码: {result.error_code.val}")
        elif status == 2:  # CANCELED
            self.get_logger().error("运动目标被取消")
        else:
            self.get_logger().error(f"未知结果代码: {status}")
        
        # 设置完成标志，让主循环退出
        self.task_completed = True
    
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
        else:
            self.get_logger().warn("无法获取当前机器人位置")
        
        self.get_logger().info("==========================================")
    
    def print_target_pose(self):
        """打印目标位姿信息"""
        self.get_logger().info("=== 目标位姿信息 ===")
        self.get_logger().info(
            f"目标位置: x={self.target_pose.position.x:.3f}, "
            f"y={self.target_pose.position.y:.3f}, z={self.target_pose.position.z:.3f}"
        )
        self.get_logger().info("==================")
    
    def read_real_time_end_effector_pose(self):
        """读取实时末端执行器位姿"""
        self.get_logger().info("=== 最终位置检查 ===")
        
        if self.latest_franka_state:
            ee_pose = self.latest_franka_state.o_t_ee.pose
            
            # 提取位置
            x = ee_pose.position.x
            y = ee_pose.position.y
            z = ee_pose.position.z
            
            self.get_logger().info(f"实际到达位置: x={x:.3f}, y={y:.3f}, z={z:.3f}")
            
            # 计算位置误差
            pos_error = math.sqrt(
                (x - self.target_pose.position.x) ** 2 +
                (y - self.target_pose.position.y) ** 2 +
                (z - self.target_pose.position.z) ** 2
            )
            
            self.get_logger().info(f"位置误差: {pos_error:.4f} m ({pos_error * 100:.1f} cm)")
            
            # 精度评估
            if pos_error < 0.02:
                self.get_logger().info("✅ 优秀精度!")
            elif pos_error < 0.05:
                self.get_logger().info("✅ 良好精度")
            elif pos_error < 0.1:
                self.get_logger().warn("⚠️  一般精度")
            else:
                self.get_logger().error("❌ 精度不佳 - 可能需要调整MoveIt配置")
        
        self.get_logger().info("================")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    node = SimpleMoveItClientNode()
    
    try:
        # 使用自定义循环而不是rclpy.spin()，以便能够检查完成状态
        while rclpy.ok() and not node.task_completed:
            rclpy.spin_once(node, timeout_sec=0.1)
            
        # 任务完成，正常退出
        node.get_logger().info("任务完成，程序正常退出")
        
    except KeyboardInterrupt:
        node.get_logger().info("收到中断信号，程序退出")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

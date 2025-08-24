#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import time
import math

# Action和消息导入
from moveit_msgs.action import MoveGroup
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, WorkspaceParameters, JointConstraint
from sensor_msgs.msg import JointState
from franka_msgs.msg import FrankaRobotState
from shape_msgs.msg import SolidPrimitive
from franka_msgs.action import Move

# TF2导入
import tf2_ros
from tf2_ros import TransformException
import tf2_geometry_msgs
from scipy.spatial.transform import Rotation as R


class PickAndPlaceNode(Node):
    """
    完整的抓取和释放序列节点
    步骤：
    1. 移动到指定位置
    2. 收紧夹爪到5cm
    3. 移动到默认起始点
    4. 缓慢松开夹爪
    """
    
    def __init__(self):
        super().__init__('pick_and_place_node_py')
        
        # 创建MoveGroup Action客户端
        self._moveit_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )
        
        # 创建夹爪Action客户端
        self._gripper_client = ActionClient(
            self,
            Move,
            '/franka_gripper/move'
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
        self.task_completed = False
        self.current_step = 0  # 当前执行步骤
        self.step_timer = None  # 步骤定时器
        
        # 定义默认起始点的关节角度 (Franka的标准home位置)
        self.home_joint_positions = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
        
        # 创建定时器，5秒后开始执行序列
        self.timer = self.create_timer(5.0, self.start_sequence)
        
        self.get_logger().info("Pick and Place Node (Python) 已启动")
        self.get_logger().info("即将执行抓取和释放序列：")
        self.get_logger().info("1. 移动到指定位置")
        self.get_logger().info("2. 收紧夹爪到5cm")
        self.get_logger().info("3. 移动到默认起始点")
        self.get_logger().info("4. 缓慢松开夹爪")
    
    def franka_state_callback(self, msg):
        """Franka状态回调函数"""
        self.latest_franka_state = msg
    
    def start_sequence(self):
        """开始执行抓取序列"""
        self.timer.cancel()
        self.current_step = 1
        self.execute_step_1_move_to_target()
    
    def execute_step_1_move_to_target(self):
        """步骤1: 移动到指定位置"""
        self.get_logger().info("\n🎯 === 步骤1: 移动到指定位置 ===")
        
        # 打印当前机器人位置
        self.print_current_robot_pose()
        
        # 等待MoveIt Action服务器
        if not self._moveit_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("MoveIt Action服务器在10秒内未响应")
            self.task_completed = True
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
        request.start_state.is_diff = True
        
        # 设置抓取目标位置
        target_pose = Pose()
        target_pose.position.x = 0.3
        target_pose.position.y = -0.2
        target_pose.position.z = 0.4  # 稍微低一点，方便抓取
        
        # 使用末端朝下的姿态
        rotation = R.from_euler('xyz', [-math.pi, 0.0, 0.0])
        quaternion = rotation.as_quat()
        target_pose.orientation.x = quaternion[0]
        target_pose.orientation.y = quaternion[1]
        target_pose.orientation.z = quaternion[2]
        target_pose.orientation.w = quaternion[3]
        
        self.target_pose = target_pose
        self.print_target_pose("抓取位置")
        
        # 设置工作空间
        workspace_params = WorkspaceParameters()
        workspace_params.header.frame_id = "fr3_link0"
        workspace_params.min_corner.x = -0.8
        workspace_params.min_corner.y = -0.8
        workspace_params.min_corner.z = 0.0
        workspace_params.max_corner.x = 0.8
        workspace_params.max_corner.y = 0.8
        workspace_params.max_corner.z = 1.0
        request.workspace_parameters = workspace_params
        
        # 设置约束
        constraints = Constraints()
        
        # 位置约束 - 使用球形区域
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "fr3_link0"
        position_constraint.link_name = "fr3_hand_tcp"
        
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.02]  # 2cm半径
        
        position_constraint.constraint_region.primitives.append(sphere)
        position_constraint.constraint_region.primitive_poses.append(target_pose)
        position_constraint.weight = 1.0
        
        # 姿态约束 - 宽松设置
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = "fr3_link0"
        orientation_constraint.link_name = "fr3_hand_tcp"
        orientation_constraint.orientation = target_pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.3
        orientation_constraint.absolute_y_axis_tolerance = 0.3
        orientation_constraint.absolute_z_axis_tolerance = 0.3
        orientation_constraint.weight = 0.1
        
        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)
        request.goal_constraints.append(constraints)
        
        self.get_logger().info("发送移动到抓取位置的请求...")
        
        # 发送目标
        send_goal_future = self._moveit_client.send_goal_async(
            goal_msg,
            feedback_callback=self.moveit_feedback_callback
        )
        send_goal_future.add_done_callback(self.step1_goal_response_callback)
    
    def step1_goal_response_callback(self, future):
        """步骤1的目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("步骤1：移动目标被服务器拒绝")
            self.task_completed = True
            return
        
        self.get_logger().info("步骤1：移动目标被服务器接受，等待结果...")
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.step1_result_callback)
    
    def step1_result_callback(self, future):
        """步骤1的结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("✅ 步骤1完成：成功移动到抓取位置!")
            
            # 等待运动稳定
            time.sleep(0.5)
            self.read_real_time_end_effector_pose("抓取位置")
            
            # 继续执行步骤2 - 取消之前的定时器并创建新的
            if hasattr(self, 'step_timer') and self.step_timer:
                self.step_timer.cancel()
            self.current_step = 2
            self.step_timer = self.create_timer(2.0, self.execute_step_2_grasp)
            
        else:
            self.get_logger().error(f"❌ 步骤1失败：移动到抓取位置失败，状态码: {status}")
            if result and hasattr(result, 'error_code'):
                self.get_logger().error(f"错误代码: {result.error_code.val}")
            self.task_completed = True
    
    def execute_step_2_grasp(self):
        """步骤2: 收紧夹爪到5cm"""
        # 防止重复执行
        if self.current_step != 2:
            return
            
        self.get_logger().info("\n🤏 === 步骤2: 收紧夹爪到5cm ===")
        
        # 取消定时器防止重复调用
        if hasattr(self, 'step_timer') and self.step_timer:
            self.step_timer.cancel()
            self.step_timer = None
        
        # 等待夹爪Action服务器
        self.get_logger().info("正在连接夹爪Action服务器...")
        if not self._gripper_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error("夹爪Action服务器在15秒内未响应")
            self.task_completed = True
            return
        
        self.get_logger().info("✅ 成功连接到夹爪Action服务器!")
        
        # 创建夹爪抓取目标
        grasp_goal = Move.Goal()
        grasp_goal.width = 0.05  # 5cm = 0.05m 夹爪间距
        grasp_goal.speed = 0.05  # 移动速度 5cm/s
        
        self.get_logger().info(f"设置夹爪间距: {grasp_goal.width * 100:.1f}cm")
        self.get_logger().info(f"设置移动速度: {grasp_goal.speed * 100:.1f}cm/s")
        
        # 发送夹爪目标
        send_goal_future = self._gripper_client.send_goal_async(grasp_goal)
        send_goal_future.add_done_callback(self.step2_goal_response_callback)
    
    def step2_goal_response_callback(self, future):
        """步骤2的目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("步骤2：夹爪目标被服务器拒绝")
            self.task_completed = True
            return
        
        self.get_logger().info("步骤2：夹爪目标被服务器接受，等待结果...")
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.step2_result_callback)
    
    def step2_result_callback(self, future):
        """步骤2的结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("✅ 步骤2完成：夹爪成功收紧到5cm!")
            if result:
                self.get_logger().info(f"夹爪移动成功: {result.success}")
            
            # 继续执行步骤3 - 取消之前的定时器并创建新的
            if hasattr(self, 'step_timer') and self.step_timer:
                self.step_timer.cancel()
            self.current_step = 3
            self.step_timer = self.create_timer(2.0, self.execute_step_3_move_to_home)
            
        else:
            self.get_logger().error(f"❌ 步骤2失败：夹爪收紧失败，状态码: {status}")
            self.task_completed = True
    
    def execute_step_3_move_to_home(self):
        """步骤3: 移动到默认起始点"""
        # 防止重复执行
        if self.current_step != 3:
            return
            
        self.get_logger().info("\n🏠 === 步骤3: 移动到默认起始点 ===")
        
        # 取消定时器防止重复调用
        if hasattr(self, 'step_timer') and self.step_timer:
            self.step_timer.cancel()
            self.step_timer = None
        
        # 创建运动目标 - 使用关节空间规划
        goal_msg = MoveGroup.Goal()
        request = goal_msg.request
        
        request.group_name = "fr3_arm"
        request.planner_id = "RRTConnectkConfigDefault"
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 0.2  # 稍快一些
        request.max_acceleration_scaling_factor = 0.2
        request.start_state.is_diff = True
        
        # 使用关节空间目标（更可靠）
        constraints = Constraints()
        joint_names = ['fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4', 
                      'fr3_joint5', 'fr3_joint6', 'fr3_joint7']
        
        for i, (joint_name, target_position) in enumerate(zip(joint_names, self.home_joint_positions)):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint_name
            joint_constraint.position = target_position
            joint_constraint.tolerance_above = 0.01
            joint_constraint.tolerance_below = 0.01
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)
        
        request.goal_constraints.append(constraints)
        
        self.get_logger().info("发送移动到默认起始点的请求...")
        self.get_logger().info("目标关节角度 (弧度):")
        for name, angle in zip(joint_names, self.home_joint_positions):
            self.get_logger().info(f"  {name}: {angle:.3f} ({math.degrees(angle):.1f}°)")
        
        # 发送目标
        send_goal_future = self._moveit_client.send_goal_async(
            goal_msg,
            feedback_callback=self.moveit_feedback_callback
        )
        send_goal_future.add_done_callback(self.step3_goal_response_callback)
    
    def step3_goal_response_callback(self, future):
        """步骤3的目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("步骤3：移动到起始点目标被服务器拒绝")
            self.task_completed = True
            return
        
        self.get_logger().info("步骤3：移动到起始点目标被服务器接受，等待结果...")
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.step3_result_callback)
    
    def step3_result_callback(self, future):
        """步骤3的结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("✅ 步骤3完成：成功移动到默认起始点!")
            
            # 等待运动稳定
            time.sleep(0.5)
            self.check_joint_accuracy()
            
            # 继续执行步骤4 - 取消之前的定时器并创建新的
            if hasattr(self, 'step_timer') and self.step_timer:
                self.step_timer.cancel()
            self.current_step = 4
            self.step_timer = self.create_timer(2.0, self.execute_step_4_release)
            
        else:
            self.get_logger().error(f"❌ 步骤3失败：移动到起始点失败，状态码: {status}")
            if result and hasattr(result, 'error_code'):
                self.get_logger().error(f"错误代码: {result.error_code.val}")
            self.task_completed = True
    
    def execute_step_4_release(self):
        """步骤4: 缓慢松开夹爪"""
        # 防止重复执行
        if self.current_step != 4:
            return
            
        self.get_logger().info("\n🖐️  === 步骤4: 缓慢松开夹爪 ===")
        
        # 取消定时器防止重复调用
        if hasattr(self, 'step_timer') and self.step_timer:
            self.step_timer.cancel()
            self.step_timer = None
        
        # 创建夹爪释放目标
        grasp_goal = Move.Goal()
        grasp_goal.width = 0.08  # 完全打开到8cm
        grasp_goal.speed = 0.02  # 缓慢速度 2cm/s
        
        self.get_logger().info(f"设置夹爪间距: {grasp_goal.width * 100:.1f}cm (完全打开)")
        self.get_logger().info(f"设置移动速度: {grasp_goal.speed * 100:.1f}cm/s (缓慢)")
        
        # 发送夹爪目标
        send_goal_future = self._gripper_client.send_goal_async(grasp_goal)
        send_goal_future.add_done_callback(self.step4_goal_response_callback)
    
    def step4_goal_response_callback(self, future):
        """步骤4的目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("步骤4：夹爪释放目标被服务器拒绝")
            self.task_completed = True
            return
        
        self.get_logger().info("步骤4：夹爪释放目标被服务器接受，等待结果...")
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.step4_result_callback)
    
    def step4_result_callback(self, future):
        """步骤4的结果回调"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("✅ 步骤4完成：夹爪成功缓慢松开!")
            if result:
                self.get_logger().info(f"夹爪移动成功: {result.success}")
            
            # 所有步骤完成
            self.complete_sequence()
            
        else:
            self.get_logger().error(f"❌ 步骤4失败：夹爪释放失败，状态码: {status}")
            self.task_completed = True
    
    def complete_sequence(self):
        """完成整个抓取释放序列"""
        self.get_logger().info("\n🎉 === 抓取和释放序列全部完成! ===")
        self.get_logger().info("执行总结:")
        self.get_logger().info("✅ 1. 成功移动到抓取位置")
        self.get_logger().info("✅ 2. 成功收紧夹爪到5cm")
        self.get_logger().info("✅ 3. 成功移动到默认起始点")
        self.get_logger().info("✅ 4. 成功缓慢松开夹爪")
        self.get_logger().info("🏁 任务完成!")
        
        self.task_completed = True
    
    def moveit_feedback_callback(self, feedback_msg):
        """MoveIt反馈回调"""
        feedback = feedback_msg.feedback
        self.get_logger().info(f"步骤{self.current_step} MoveIt反馈: {feedback.state}")
    
    def print_current_robot_pose(self):
        """打印当前机器人位置"""
        self.get_logger().info("=== 当前机器人位置 ===")
        
        time.sleep(0.1)
        
        if self.latest_franka_state:
            current_pose = self.latest_franka_state.o_t_ee.pose
            self.get_logger().info(
                f"当前位置: x={current_pose.position.x:.3f}, "
                f"y={current_pose.position.y:.3f}, z={current_pose.position.z:.3f}"
            )
        else:
            self.get_logger().warn("无法获取当前机器人位置")
        
        self.get_logger().info("==========================")
    
    def print_target_pose(self, description):
        """打印目标位姿信息"""
        self.get_logger().info(f"=== {description}目标位姿 ===")
        self.get_logger().info(
            f"目标位置: x={self.target_pose.position.x:.3f}, "
            f"y={self.target_pose.position.y:.3f}, z={self.target_pose.position.z:.3f}"
        )
        self.get_logger().info("===========================")
    
    def read_real_time_end_effector_pose(self, description):
        """读取实时末端执行器位姿"""
        self.get_logger().info(f"=== {description}精度检查 ===")
        
        if self.latest_franka_state:
            ee_pose = self.latest_franka_state.o_t_ee.pose
            
            x = ee_pose.position.x
            y = ee_pose.position.y
            z = ee_pose.position.z
            
            self.get_logger().info(f"实际到达位置: x={x:.3f}, y={y:.3f}, z={z:.3f}")
            
            # 只对抓取位置检查精度，默认起始点不检查笛卡尔精度
            if self.target_pose and description == "抓取位置":
                pos_error = math.sqrt(
                    (x - self.target_pose.position.x) ** 2 +
                    (y - self.target_pose.position.y) ** 2 +
                    (z - self.target_pose.position.z) ** 2
                )
                
                self.get_logger().info(f"位置误差: {pos_error:.4f} m ({pos_error * 100:.1f} cm)")
                
                if pos_error < 0.02:
                    self.get_logger().info("✅ 优秀精度!")
                elif pos_error < 0.05:
                    self.get_logger().info("✅ 良好精度")
                else:
                    self.get_logger().warn("⚠️  一般精度")
            elif description == "默认起始点":
                self.get_logger().info("✅ 成功到达默认关节配置位置")
                self.get_logger().info("📍 注：默认起始点使用关节空间规划，位置以关节角度为准")
        
        self.get_logger().info("==================")
    
    def check_joint_accuracy(self):
        """检查关节角度精度"""
        self.get_logger().info("=== 默认起始点关节精度检查 ===")
        
        if self.latest_franka_state:
            # 获取当前关节状态
            current_joints = self.latest_franka_state.measured_joint_state.position  # 当前关节角度
            joint_names = ['fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4', 
                          'fr3_joint5', 'fr3_joint6', 'fr3_joint7']
            
            total_error = 0.0
            max_error = 0.0
            
            self.get_logger().info("关节角度对比 (目标 vs 实际):")
            
            for i, joint_name in enumerate(joint_names):
                target_angle = self.home_joint_positions[i]
                actual_angle = current_joints[i]
                error = abs(actual_angle - target_angle)
                total_error += error
                max_error = max(max_error, error)
                
                self.get_logger().info(
                    f"  {joint_name}: {target_angle:.3f} vs {actual_angle:.3f} "
                    f"(误差: {error:.4f} rad = {math.degrees(error):.2f}°)"
                )
            
            avg_error = total_error / len(joint_names)
            
            self.get_logger().info(f"平均关节误差: {avg_error:.4f} rad ({math.degrees(avg_error):.2f}°)")
            self.get_logger().info(f"最大关节误差: {max_error:.4f} rad ({math.degrees(max_error):.2f}°)")
            
            if max_error < 0.01:  # 1度以内
                self.get_logger().info("✅ 优秀关节精度!")
            elif max_error < 0.05:  # 3度以内
                self.get_logger().info("✅ 良好关节精度!")
            else:
                self.get_logger().warn("⚠️  一般关节精度")
                
            # 显示末端执行器位置（仅供参考）
            ee_pose = self.latest_franka_state.o_t_ee.pose
            self.get_logger().info(f"末端执行器位置: x={ee_pose.position.x:.3f}, y={ee_pose.position.y:.3f}, z={ee_pose.position.z:.3f}")
        
        self.get_logger().info("==========================")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    node = PickAndPlaceNode()
    
    try:
        # 使用自定义循环，检查完成状态
        while rclpy.ok() and not node.task_completed:
            rclpy.spin_once(node, timeout_sec=0.1)
            
        # 任务完成，正常退出
        node.get_logger().info("抓取释放序列完成，程序正常退出")
        
    except KeyboardInterrupt:
        node.get_logger().info("收到中断信号，程序退出")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

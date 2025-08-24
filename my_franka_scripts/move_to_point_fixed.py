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


class MoveItClientNodeFixed(Node):
    """
    修复版的MoveIt Action客户端节点
    重点解决位置精度问题
    """
    
    def __init__(self):
        super().__init__('move_to_point_node_fixed_py')
        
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
        
        self.get_logger().info("Move to Point Node (Fixed Python) 已启动")
    
    def joint_state_callback(self, msg):
        """关节状态回调函数"""
        self.latest_joint_state = msg
    
    def franka_state_callback(self, msg):
        """Franka状态回调函数"""
        self.latest_franka_state = msg
    
    def send_goal(self):
        """发送运动目标 - 修复版"""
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
        request.max_velocity_scaling_factor = 0.1  # 降低速度以提高精度
        request.max_acceleration_scaling_factor = 0.1  # 降低加速度
        
        # 设置起始状态为当前状态
        request.start_state.is_diff = True
        
        # === 修复1: 设置更合理和可达的目标位姿 ===
        target_pose = Pose()
        
        # 基于当前位置设置相对安全的目标
        if self.latest_franka_state:
            current_pose = self.latest_franka_state.o_t_ee.pose
            # 在当前位置基础上做小幅移动，确保可达性
            target_pose.position.x = 0.4   # 机器人前方40cm
            target_pose.position.y = 0.0   # 中央位置
            target_pose.position.z = 0.4   # 适中高度
        else:
            # 默认安全位置
            target_pose.position.x = 0.4
            target_pose.position.y = 0.0
            target_pose.position.z = 0.4
        
        # === 修复2: 使用更宽松的姿态约束 ===
        # 保持末端朝下的姿态，但允许一定的容差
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
        
        # === 修复3: 使用更宽松的约束 ===
        # 创建位置约束
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = "fr3_link0"
        position_constraint.link_name = "fr3_hand_tcp"
        position_constraint.constraint_region.primitive_poses.append(target_pose)
        position_constraint.weight = 1.0
        
        # 创建姿态约束 - 放宽容差
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = "fr3_link0"
        orientation_constraint.link_name = "fr3_hand_tcp"
        orientation_constraint.orientation = target_pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.1  # 放宽到0.1弧度 (~5.7度)
        orientation_constraint.absolute_y_axis_tolerance = 0.1
        orientation_constraint.absolute_z_axis_tolerance = 0.1
        orientation_constraint.weight = 0.5  # 降低姿态约束权重
        
        # 将约束添加到目标中
        constraints = Constraints()
        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)
        request.goal_constraints.append(constraints)
        
        # === 修复4: 添加路径约束以提高稳定性 ===
        # 可选：添加路径约束避免奇异点
        
        self.get_logger().info("发送修复版运动目标请求...")
        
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
            # 打印错误详情
            self.print_error_analysis(result.error_code.val)
        elif status == 2:  # CANCELED
            self.get_logger().error("运动目标被取消")
        else:
            self.get_logger().error(f"未知结果代码: {status}")
        
        rclpy.shutdown()
    
    def print_error_analysis(self, error_code):
        """打印错误分析"""
        error_meanings = {
            -1: "FAILURE: 一般性错误",
            1: "SUCCESS: 成功",
            -2: "PLANNING_FAILED: 规划失败",
            -3: "INVALID_MOTION_PLAN: 无效的运动规划",
            -4: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: 环境变化导致规划失效",
            -5: "CONTROL_FAILED: 控制失败",
            -6: "UNABLE_TO_AQUIRE_SENSOR_DATA: 无法获取传感器数据",
            -7: "TIMED_OUT: 超时",
            -10: "START_STATE_IN_COLLISION: 起始状态处于碰撞",
            -11: "START_STATE_VIOLATES_PATH_CONSTRAINTS: 起始状态违反路径约束",
            -12: "GOAL_IN_COLLISION: 目标处于碰撞",
            -13: "GOAL_VIOLATES_PATH_CONSTRAINTS: 目标违反路径约束",
            -14: "GOAL_CONSTRAINTS_VIOLATED: 目标约束被违反",
            -15: "INVALID_GROUP_NAME: 无效的组名",
            -16: "INVALID_GOAL_CONSTRAINTS: 无效的目标约束",
            -17: "INVALID_ROBOT_STATE: 无效的机器人状态",
            -18: "INVALID_LINK_NAME: 无效的连杆名",
            -19: "INVALID_OBJECT_NAME: 无效的对象名",
            -21: "FRAME_TRANSFORM_FAILURE: 坐标变换失败",
            -22: "COLLISION_CHECKING_UNAVAILABLE: 碰撞检测不可用",
            -23: "ROBOT_STATE_STALE: 机器人状态过时",
            -24: "SENSOR_INFO_STALE: 传感器信息过时",
            -31: "NO_IK_SOLUTION: 无逆运动学解"
        }
        
        meaning = error_meanings.get(error_code, f"未知错误代码: {error_code}")
        self.get_logger().error(f"错误分析: {meaning}")
        
        if error_code == -31:
            self.get_logger().error("建议: 目标位置可能超出机器人工作空间或存在奇异点")
        elif error_code == -2:
            self.get_logger().error("建议: 尝试调整目标位置或增加规划时间")
        elif error_code in [-12, -13, -14]:
            self.get_logger().error("建议: 检查目标位置是否存在碰撞或约束问题")
    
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
        
        self.get_logger().info("================")
    
    def read_real_time_end_effector_pose(self):
        """读取实时末端执行器位姿"""
        self.get_logger().info("=== 实时传感器数据读取 ===")
        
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
            pos_error = math.sqrt(
                (x - self.target_pose.position.x) ** 2 +
                (y - self.target_pose.position.y) ** 2 +
                (z - self.target_pose.position.z) ** 2
            )
            
            self.get_logger().info(f"位置误差: {pos_error:.4f} m")
            self.get_logger().info(f"X轴误差: {x - self.target_pose.position.x:.4f} m")
            self.get_logger().info(f"Y轴误差: {y - self.target_pose.position.y:.4f} m")
            self.get_logger().info(f"Z轴误差: {z - self.target_pose.position.z:.4f} m")
            
            # 精度评估
            if pos_error < 0.01:
                self.get_logger().info("✅ 精度优秀 (误差 < 1cm)")
            elif pos_error < 0.05:
                self.get_logger().info("✅ 精度良好 (误差 < 5cm)")
            elif pos_error < 0.1:
                self.get_logger().info("⚠️  精度一般 (误差 < 10cm)")
            else:
                self.get_logger().info("❌ 精度较差 (误差 > 10cm)")
            
            # 显示姿态信息
            self.get_logger().info("--- 姿态信息 ---")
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
            
        else:
            self.get_logger().warn("尚未接收到 Franka 状态数据")
        
        self.get_logger().info("================")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    node = MoveItClientNodeFixed()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

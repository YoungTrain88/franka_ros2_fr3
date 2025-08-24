# draw_square.py

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, Constraints, JointConstraint, PositionConstraint, OrientationConstraint
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import MoveItErrorCodes

import threading
import time
from copy import deepcopy

class SquarePlanner(Node):
    """
    一个通过MoveIt! 2控制Franka机械臂画正方形的ROS 2节点。
    """
    def __init__(self):
        super().__init__('draw_square_node')
        self.get_logger().info("节点 'draw_square_node' 已启动。")

        # 初始化MoveGroup的Action客户端
        self._action_client = ActionClient(self, MoveGroup, '/move_action')
        
        # 确保Action服务器可用
        self.get_logger().info("正在等待 /move_action 服务器...")
        self._action_client.wait_for_server()
        self.get_logger().info("/move_action 服务器已连接。")

    def create_move_goal(self, pose: Pose) -> MoveGroup.Goal:
        """根据目标位姿创建一个MoveGroup的Action Goal"""
        
        goal_msg = MoveGroup.Goal()
        
        # 设置请求
        goal_msg.request.group_name = 'panda_arm'
        goal_msg.request.num_planning_attempts = 5
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.planner_id = 'ompl'
        goal_msg.request.start_state.is_diff = True
        
        # 设置目标约束
        goal_constraints = Constraints()
        position_constraints = PositionConstraint()
        position_constraints.header.frame_id = 'panda_link0'
        position_constraints.link_name = 'panda_link8' # 末端执行器连杆
        position_constraints.constraint_region.primitive_poses.append(pose)
        goal_constraints.position_constraints.append(position_constraints)

        orientation_constraints = OrientationConstraint()
        orientation_constraints.header.frame_id = 'panda_link0'
        orientation_constraints.link_name = 'panda_link8'
        orientation_constraints.orientation = pose.orientation
        orientation_constraints.absolute_x_axis_tolerance = 0.1
        orientation_constraints.absolute_y_axis_tolerance = 0.1
        orientation_constraints.absolute_z_axis_tolerance = 0.1
        goal_constraints.orientation_constraints.append(orientation_constraints)

        goal_msg.request.goal_constraints.append(goal_constraints)
        
        # 设置规划选项
        goal_msg.planning_options.plan_only = False
        goal_msg.planning_options.replan = True
        goal_msg.planning_options.replan_attempts = 5

        return goal_msg

    def send_goal_and_wait(self, pose: Pose):
        """发送目标并等待结果"""
        goal = self.create_move_goal(pose)
        
        self.get_logger().info("正在发送目标...")
        future = self._action_client.send_goal_async(goal)
        
        # 等待目标被接受
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('目标被拒绝！')
            return False

        self.get_logger().info('目标已接受。等待执行完成...')
        
        # 等待执行结果
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        
        if result.error_code.val == MoveItErrorCodes.SUCCESS:
            self.get_logger().info('运动成功！')
            return True
        else:
            self.get_logger().error(f'运动失败，错误码: {result.error_code.val}')
            return False

    def run_square_path(self):
        """定义并执行画正方形的路径"""
        self.get_logger().info("准备开始画正方形...")
        
        # 1. 定义正方形的中心和尺寸
        center_x = 0.36
        center_y = 0.0
        center_z = 0.59
        side_length = 0.1
        
        # 保持一个固定的姿态（例如，末端朝下）
        orientation = Quaternion(x=0.923, y=-0.38, z=0.0, w=0.0)

        # 2. 定义四个顶点的位姿
        half_side = side_length / 2.0
        
        # 首先移动到一个起始/预备位置
        start_pose = Pose(position=Point(x=center_x, y=center_y, z=center_z + half_side*2), orientation=orientation)

        p1 = Pose(position=Point(x=center_x, y=center_y - half_side, z=center_z + half_side), orientation=orientation)
        p2 = Pose(position=Point(x=center_x, y=center_y + half_side, z=center_z + half_side), orientation=orientation)
        p3 = Pose(position=Point(x=center_x, y=center_y + half_side, z=center_z - half_side), orientation=orientation)
        p4 = Pose(position=Point(x=center_x, y=center_y - half_side, z=center_z - half_side), orientation=orientation)

        waypoints = [start_pose, p1, p2, p3, p4, p1] # 最后一个回到p1，形成闭环

        # 3. 依次移动到每个顶点
        for i, pose in enumerate(waypoints):
            self.get_logger().info(f"正在前往路径点 {i}...")
            if not self.send_goal_and_wait(pose):
                self.get_logger().error("路径执行中断。")
                return # 如果任何一步失败，则停止
            time.sleep(1) # 每一步之间暂停一下

        self.get_logger().info("正方形轨迹完成！")

def main(args=None):
    rclpy.init(args=args)
    
    # 创建我们的节点
    node = SquarePlanner()
    
    # 关键改动：创建一个多线程执行器
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    
    # 仍然在独立的线程中运行主要的运动逻辑
    thread = threading.Thread(target=node.run_square_path)
    thread.start()
    
    # 主线程现在只负责旋转这个多线程执行器
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    
    # 等待后台线程结束并清理
    thread.join()
    executor.shutdown() # 确保执行器被关闭
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

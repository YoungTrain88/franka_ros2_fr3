# draw_square_cartesian.py

import rclpy
import moveit_commander
from moveit_commander import MoveGroupCommander, RobotCommander, PlanningSceneInterface
from geometry_msgs.msg import Pose
from copy import deepcopy

def main(args=None):
    # --- 初始化 ---
    rclpy.init(args=args)
    moveit_commander.roscpp_initialize(args)
    
    robot = RobotCommander()
    scene = PlanningSceneInterface()
    move_group = MoveGroupCommander("fr3_arm") # 使用您的规划组名称
    
    node = rclpy.create_node('draw_square_cartesian_node')
    logger = node.get_logger()
    logger.info("节点 'draw_square_cartesian_node' 已启动。")

    # --- 核心逻辑 ---
    try:
        # 1. 移动到一个已知的、安全的“Ready”姿态
        logger.info("正在前往 'Ready' 预备姿态...")
        move_group.set_named_target("ready") # "ready" 是franka_moveit_config中预定义好的姿态名
        plan_success = move_group.go(wait=True)
        if not plan_success:
            logger.error("前往 'Ready' 姿态失败！")
            return

        # 等待机器人稳定
        move_group.stop()
        move_group.clear_pose_targets()
        
        # 2. 获取当前位姿作为我们画图的起点
        start_pose = move_group.get_current_pose().pose
        logger.info(f"当前起点位姿: {start_pose.position}")
        
        # 3. 创建一个路径点列表 (waypoints)
        waypoints = []
        side_length = 0.15 # 正方形边长
        
        # 第一个点是当前位置
        wpose = deepcopy(start_pose)
        waypoints.append(deepcopy(wpose))
        
        # 第二个点：在Y轴上移动
        wpose.position.y += side_length
        waypoints.append(deepcopy(wpose))
        
        # 第三个点：在Z轴上移动
        wpose.position.z -= side_length
        waypoints.append(deepcopy(wpose))
        
        # 第四个点：在Y轴上移回
        wpose.position.y -= side_length
        waypoints.append(deepcopy(wpose))
        
        # 第五个点：在Z轴上移回，回到起点，形成闭环
        wpose.position.z += side_length
        waypoints.append(deepcopy(wpose))
        
        # 4. 计算笛卡尔路径
        logger.info("正在计算笛卡尔路径...")
        # eef_step设为0.01米意味着每隔1厘米计算一个路径点
        # jump_threshold设为0.0意味着禁用跳跃检测（在仿真中通常可以设为0）
        (plan, fraction) = move_group.compute_cartesian_path(
                                       waypoints,   # 路径点列表
                                       0.01,        # eef_step
                                       0.0)         # jump_threshold

        # 检查规划成功率
        if fraction < 1.0:
            logger.warning(f"路径规划不完全，成功率: {fraction*100.0}%")
        else:
            logger.info("笛卡尔路径规划成功！")
            
        # 5. 执行规划好的轨迹
        if fraction > 0.8: # 只要成功率大于80%就执行
            logger.info("正在执行轨迹...")
            move_group.execute(plan, wait=True)
            logger.info("轨迹执行完毕。")
        else:
            logger.error("规划成功率过低，不执行轨迹。")

    except Exception as e:
        logger.error(f"发生异常: {e}")
    finally:
        # --- 清理 ---
        logger.info("关闭节点。")
        moveit_commander.roscpp_shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

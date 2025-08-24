// pose_goal_node.cpp (健壮版本)

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include <moveit/move_group_interface/move_group_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// 使用别名，让代码更清晰
using moveit::planning_interface::MoveGroupInterface;

class PoseGoalNode : public rclcpp::Node
{
public:
    PoseGoalNode() : Node("pose_goal_node")
    {
        RCLCPP_INFO(this->get_logger(), "节点已启动，准备在1秒后执行运动规划...");

        // 使用单次定时器。这可以确保节点的构造和初始化完全结束后，再执行我们的运动规划逻辑。
        // 这是ROS 2中一个非常健壮的设计模式，可以避免很多时序问题。
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&PoseGoalNode::run_planning, this));
    }

private:
    void run_planning()
    {
        // 定时器触发后，我们只执行一次，所以立即取消它
        this->timer_->cancel();

        RCLCPP_INFO(this->get_logger(), "定时器触发，开始初始化MoveGroupInterface...");

        // --- 1. 初始化 MoveGroupInterface ---
        // 我们将节点接口(this)和规划组名称传递给它
        // 注意：MoveGroupInterface的构造函数会阻塞，直到成功连接到move_group节点
        auto move_group_interface = MoveGroupInterface(shared_from_this(), "fr3_arm");

        // --- 2. 设定目标位姿 ---
        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = 0.4;
        target_pose.position.y = 0.1;
        target_pose.position.z = 0.5;

        tf2::Quaternion q;
        q.setRPY(3.14, 0.0, 0.0); // Roll: 180度, Pitch: 0, Yaw: 0
        target_pose.orientation = tf2::toMsg(q);

        RCLCPP_INFO(this->get_logger(), "目标位姿设定完毕。");
        move_group_interface.setPoseTarget(target_pose);

        // --- 3. 规划与执行 ---
        RCLCPP_INFO(this->get_logger(), "开始规划路径...");
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        
        bool success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            RCLCPP_INFO(this->get_logger(), "规划成功！开始执行...");
            move_group_interface.execute(my_plan);
        } else {
            RCLCPP_ERROR(this->get_logger(), "路径规划失败！");
        }
        
        // 任务完成，关闭节点
        RCLCPP_INFO(this->get_logger(), "任务完成，节点将在2秒后关闭。");
        std::this_thread::sleep_for(std::chrono::seconds(2));
        rclcpp::shutdown();
    }

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    
    // 创建并旋转我们的健壮节点
    auto node = std::make_shared<PoseGoalNode>();
    rclcpp::spin(node);
    
    // rclcpp::shutdown() 会在节点内部被调用
    return 0;
}

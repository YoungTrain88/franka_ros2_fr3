#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// 简化版的MoveIt客户端 - 只使用基本的位置目标，不使用复杂约束
class SimpleMoveItClientNode : public rclcpp::Node
{
public:
    using MoveGroupAction = moveit_msgs::action::MoveGroup;
    using GoalHandleMoveGroup = rclcpp_action::ClientGoalHandle<MoveGroupAction>;

    explicit SimpleMoveItClientNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("simple_move_to_point_node", options)
    {
        this->client_ptr_ = rclcpp_action::create_client<MoveGroupAction>(
            this,
            "/move_action");

        franka_state_sub_ = this->create_subscription<franka_msgs::msg::FrankaRobotState>(
            "/franka_robot_state_broadcaster/robot_state", 10,
            std::bind(&SimpleMoveItClientNode::franka_state_callback, this, std::placeholders::_1));

        this->timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5000),
            std::bind(&SimpleMoveItClientNode::send_goal, this));
    }

    void send_goal()
    {
        this->timer_->cancel();

        print_current_robot_pose();

        if (!this->client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            rclcpp::shutdown();
            return;
        }

        auto goal_msg = MoveGroupAction::Goal();
        auto& request = goal_msg.request;

        // 基本设置
        request.group_name = "fr3_arm";
        request.planner_id = "RRTConnectkConfigDefault";
        request.allowed_planning_time = 10.0;
        request.max_velocity_scaling_factor = 0.1;
        request.max_acceleration_scaling_factor = 0.1;
        request.start_state.is_diff = true;

        // === 简化的目标设置 - 只设置位置目标，让MoveIt自己处理姿态 ===
        geometry_msgs::msg::Pose target_pose;
        
        // 设置一个相对安全和可达的位置
        target_pose.position.x = 0.3;   
        target_pose.position.y = -0.2;   
        target_pose.position.z = 0.5;   
        
        // 使用简单的姿态（末端朝下）
        tf2::Quaternion q;
        q.setRPY(-M_PI, 0.0, 0.0); 
        target_pose.orientation = tf2::toMsg(q);
        
        target_pose_ = target_pose;
        print_target_pose();

        // === 关键修改：使用简单的位置目标而不是复杂约束 ===
        // 方法1: 直接设置工作空间目标
        request.workspace_parameters.header.frame_id = "fr3_link0";
        request.workspace_parameters.min_corner.x = -0.8;
        request.workspace_parameters.min_corner.y = -0.8;
        request.workspace_parameters.min_corner.z = 0.0;
        request.workspace_parameters.max_corner.x = 0.8;
        request.workspace_parameters.max_corner.y = 0.8;
        request.workspace_parameters.max_corner.z = 1.0;

        // 方法2: 使用位置和姿态约束，但使用更宽松的设置
        moveit_msgs::msg::Constraints constraints;
        
        // 位置约束
        moveit_msgs::msg::PositionConstraint position_constraint;
        position_constraint.header.frame_id = "fr3_link0";
        position_constraint.link_name = "fr3_hand_tcp";
        
        // 创建一个球形区域约束而不是精确点
        shape_msgs::msg::SolidPrimitive sphere;
        sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
        sphere.dimensions.push_back(0.02); // 2cm半径的球形区域
        
        position_constraint.constraint_region.primitives.push_back(sphere);
        position_constraint.constraint_region.primitive_poses.push_back(target_pose);
        position_constraint.weight = 1.0;
        
        // 姿态约束 - 非常宽松
        moveit_msgs::msg::OrientationConstraint orientation_constraint;
        orientation_constraint.header.frame_id = "fr3_link0";
        orientation_constraint.link_name = "fr3_hand_tcp";
        orientation_constraint.orientation = target_pose.orientation;
        orientation_constraint.absolute_x_axis_tolerance = 0.5; // 很宽松的容差
        orientation_constraint.absolute_y_axis_tolerance = 0.5;
        orientation_constraint.absolute_z_axis_tolerance = 0.5;
        orientation_constraint.weight = 0.1; // 很低的权重

        constraints.position_constraints.push_back(position_constraint);
        constraints.orientation_constraints.push_back(orientation_constraint);
        request.goal_constraints.push_back(constraints);

        RCLCPP_INFO(this->get_logger(), "发送简化版目标请求...");

        auto send_goal_options = rclcpp_action::Client<MoveGroupAction>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&SimpleMoveItClientNode::goal_response_callback, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&SimpleMoveItClientNode::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&SimpleMoveItClientNode::result_callback, this, std::placeholders::_1);
        
        this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }

private:
    rclcpp_action::Client<MoveGroupAction>::SharedPtr client_ptr_;
    rclcpp::TimerBase::SharedPtr timer_;
    geometry_msgs::msg::Pose target_pose_;
    rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr franka_state_sub_;
    franka_msgs::msg::FrankaRobotState::SharedPtr latest_franka_state_;
    
    void franka_state_callback(const franka_msgs::msg::FrankaRobotState::SharedPtr msg)
    {
        latest_franka_state_ = msg;
    }
    
    void print_current_robot_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 当前机器人位置（运动前）===");
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        
        if (latest_franka_state_) {
            const auto& current_pose = latest_franka_state_->o_t_ee.pose;
            RCLCPP_INFO(this->get_logger(), "当前位置: x=%.3f, y=%.3f, z=%.3f", 
                        current_pose.position.x, current_pose.position.y, current_pose.position.z);
        } else {
            RCLCPP_WARN(this->get_logger(), "无法获取当前机器人位置");
        }
        RCLCPP_INFO(this->get_logger(), "==========================================");
    }
    
    void print_target_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 目标位姿信息 ===");
        RCLCPP_INFO(this->get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f", 
                    target_pose_.position.x, target_pose_.position.y, target_pose_.position.z);
        RCLCPP_INFO(this->get_logger(), "==================");
    }
    
    void read_real_time_end_effector_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 最终位置检查 ===");
        
        if (latest_franka_state_) {
            const auto& ee_pose = latest_franka_state_->o_t_ee.pose;
            
            double x = ee_pose.position.x;
            double y = ee_pose.position.y;
            double z = ee_pose.position.z;
            
            RCLCPP_INFO(this->get_logger(), "实际到达位置: x=%.3f, y=%.3f, z=%.3f", x, y, z);
            
            double pos_error = sqrt(
                pow(x - target_pose_.position.x, 2) +
                pow(y - target_pose_.position.y, 2) +
                pow(z - target_pose_.position.z, 2)
            );
            
            RCLCPP_INFO(this->get_logger(), "位置误差: %.4f m (%.1f cm)", pos_error, pos_error * 100);
            
            if (pos_error < 0.02) {
                RCLCPP_INFO(this->get_logger(), "✅ 优秀精度!");
            } else if (pos_error < 0.05) {
                RCLCPP_INFO(this->get_logger(), "✅ 良好精度");
            } else if (pos_error < 0.1) {
                RCLCPP_WARN(this->get_logger(), "⚠️  一般精度");
            } else {
                RCLCPP_ERROR(this->get_logger(), "❌ 精度不佳 - 可能需要调整MoveIt配置");
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "================");
    }

    void goal_response_callback(const GoalHandleMoveGroup::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
        } else {
            RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void feedback_callback(
        GoalHandleMoveGroup::SharedPtr,
        const std::shared_ptr<const MoveGroupAction::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(), "Feedback received: %s", feedback->state.c_str());
    }

    void result_callback(const GoalHandleMoveGroup::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "简化版目标执行成功!");
                rclcpp::sleep_for(std::chrono::milliseconds(500));
                read_real_time_end_effector_pose();
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal was aborted. Error code: %d", result.result->error_code.val);
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                break;
        }
        rclcpp::shutdown();
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimpleMoveItClientNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

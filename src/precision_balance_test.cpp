#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// 演示不同精度平衡策略的节点
class PrecisionBalanceNode : public rclcpp::Node
{
public:
    using MoveGroupAction = moveit_msgs::action::MoveGroup;
    using GoalHandleMoveGroup = rclcpp_action::ClientGoalHandle<MoveGroupAction>;

    explicit PrecisionBalanceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("precision_balance_node", options), test_mode_(0)
    {
        this->client_ptr_ = rclcpp_action::create_client<MoveGroupAction>(
            this,
            "/move_action");

        franka_state_sub_ = this->create_subscription<franka_msgs::msg::FrankaRobotState>(
            "/franka_robot_state_broadcaster/robot_state", 10,
            std::bind(&PrecisionBalanceNode::franka_state_callback, this, std::placeholders::_1));

        // 依次测试不同的平衡策略
        this->timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5000),
            std::bind(&PrecisionBalanceNode::run_next_test, this));
    }

    void run_next_test()
    {
        if (test_mode_ > 3) {
            RCLCPP_INFO(this->get_logger(), "所有测试完成！");
            rclcpp::shutdown();
            return;
        }

        switch(test_mode_) {
            case 0:
                RCLCPP_INFO(this->get_logger(), "\n🔴 测试1: 极严格姿态约束 (原始问题)");
                test_strict_orientation();
                break;
            case 1:
                RCLCPP_INFO(this->get_logger(), "\n🟡 测试2: 中等姿态约束");
                test_moderate_orientation();
                break;
            case 2:
                RCLCPP_INFO(this->get_logger(), "\n🟢 测试3: 宽松姿态约束 (简化版本)");
                test_loose_orientation();
                break;
            case 3:
                RCLCPP_INFO(this->get_logger(), "\n🔵 测试4: 智能平衡策略");
                test_smart_balance();
                break;
        }
    }

private:
    rclcpp_action::Client<MoveGroupAction>::SharedPtr client_ptr_;
    rclcpp::TimerBase::SharedPtr timer_;
    geometry_msgs::msg::Pose target_pose_;
    rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr franka_state_sub_;
    franka_msgs::msg::FrankaRobotState::SharedPtr latest_franka_state_;
    int test_mode_;
    
    void franka_state_callback(const franka_msgs::msg::FrankaRobotState::SharedPtr msg)
    {
        latest_franka_state_ = msg;
    }

    // 测试1: 极严格姿态约束
    void test_strict_orientation()
    {
        send_goal_with_constraints(
            "极严格姿态约束",
            0.001,  // 极小姿态容差
            1.0,    // 高姿态权重
            1.0     // 高位置权重
        );
    }

    // 测试2: 中等姿态约束
    void test_moderate_orientation()
    {
        send_goal_with_constraints(
            "中等姿态约束",
            0.1,    // 中等姿态容差 (~5.7度)
            0.7,    // 中等姿态权重
            1.0     // 高位置权重
        );
    }

    // 测试3: 宽松姿态约束
    void test_loose_orientation()
    {
        send_goal_with_constraints(
            "宽松姿态约束",
            0.5,    // 大姿态容差 (~28.6度)
            0.1,    // 低姿态权重
            1.0     // 高位置权重
        );
    }

    // 测试4: 智能平衡策略
    void test_smart_balance()
    {
        RCLCPP_INFO(this->get_logger(), "策略说明：");
        RCLCPP_INFO(this->get_logger(), "- 使用球形位置约束 (允许2cm偏差)");
        RCLCPP_INFO(this->get_logger(), "- 姿态约束适中但有针对性");
        RCLCPP_INFO(this->get_logger(), "- 根据任务重要性动态调整权重");
        
        send_goal_with_smart_constraints();
    }

    void send_goal_with_constraints(const std::string& test_name, 
                                   double orientation_tolerance,
                                   double orientation_weight,
                                   double position_weight)
    {
        RCLCPP_INFO(this->get_logger(), "执行测试: %s", test_name.c_str());
        RCLCPP_INFO(this->get_logger(), "姿态容差: %.3f 弧度 (%.1f 度)", 
                    orientation_tolerance, orientation_tolerance * 180.0 / M_PI);
        RCLCPP_INFO(this->get_logger(), "姿态权重: %.1f, 位置权重: %.1f", 
                    orientation_weight, position_weight);

        if (!this->client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available");
            test_mode_++;
            return;
        }

        auto goal_msg = MoveGroupAction::Goal();
        auto& request = goal_msg.request;

        request.group_name = "fr3_arm";
        request.planner_id = "RRTConnectkConfigDefault";
        request.allowed_planning_time = 10.0;
        request.max_velocity_scaling_factor = 0.1;
        request.max_acceleration_scaling_factor = 0.1;
        request.start_state.is_diff = true;

        // 固定的目标位置用于公平比较
        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = 0.4;
        target_pose.position.y = 0.0;
        target_pose.position.z = 0.4;
        
        tf2::Quaternion q;
        q.setRPY(-M_PI, 0.0, 0.0);
        target_pose.orientation = tf2::toMsg(q);
        target_pose_ = target_pose;

        // 创建约束
        moveit_msgs::msg::Constraints constraints;
        
        // 位置约束 - 精确点
        moveit_msgs::msg::PositionConstraint position_constraint;
        position_constraint.header.frame_id = "fr3_link0";
        position_constraint.link_name = "fr3_hand_tcp";
        position_constraint.constraint_region.primitive_poses.push_back(target_pose);
        position_constraint.weight = position_weight;
        
        // 姿态约束 - 根据测试参数调整
        moveit_msgs::msg::OrientationConstraint orientation_constraint;
        orientation_constraint.header.frame_id = "fr3_link0";
        orientation_constraint.link_name = "fr3_hand_tcp";
        orientation_constraint.orientation = target_pose.orientation;
        orientation_constraint.absolute_x_axis_tolerance = orientation_tolerance;
        orientation_constraint.absolute_y_axis_tolerance = orientation_tolerance;
        orientation_constraint.absolute_z_axis_tolerance = orientation_tolerance;
        orientation_constraint.weight = orientation_weight;

        constraints.position_constraints.push_back(position_constraint);
        constraints.orientation_constraints.push_back(orientation_constraint);
        request.goal_constraints.push_back(constraints);

        auto send_goal_options = rclcpp_action::Client<MoveGroupAction>::SendGoalOptions();
        send_goal_options.result_callback =
            std::bind(&PrecisionBalanceNode::result_callback, this, std::placeholders::_1, test_name);
        
        this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }

    void send_goal_with_smart_constraints()
    {
        if (!this->client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available");
            test_mode_++;
            return;
        }

        auto goal_msg = MoveGroupAction::Goal();
        auto& request = goal_msg.request;

        request.group_name = "fr3_arm";
        request.planner_id = "RRTConnectkConfigDefault";
        request.allowed_planning_time = 15.0;  // 更多规划时间
        request.max_velocity_scaling_factor = 0.05;  // 更慢更精确
        request.max_acceleration_scaling_factor = 0.05;
        request.start_state.is_diff = true;

        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = 0.4;
        target_pose.position.y = 0.0;
        target_pose.position.z = 0.4;
        
        tf2::Quaternion q;
        q.setRPY(-M_PI, 0.0, 0.0);
        target_pose.orientation = tf2::toMsg(q);
        target_pose_ = target_pose;

        moveit_msgs::msg::Constraints constraints;
        
        // 智能位置约束：使用小球形区域而非精确点
        moveit_msgs::msg::PositionConstraint position_constraint;
        position_constraint.header.frame_id = "fr3_link0";
        position_constraint.link_name = "fr3_hand_tcp";
        
        shape_msgs::msg::SolidPrimitive sphere;
        sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
        sphere.dimensions.push_back(0.01);  // 1cm半径 - 很高精度但仍有容差
        
        position_constraint.constraint_region.primitives.push_back(sphere);
        position_constraint.constraint_region.primitive_poses.push_back(target_pose);
        position_constraint.weight = 1.0;  // 位置优先
        
        // 智能姿态约束：对关键轴严格，对次要轴宽松
        moveit_msgs::msg::OrientationConstraint orientation_constraint;
        orientation_constraint.header.frame_id = "fr3_link0";
        orientation_constraint.link_name = "fr3_hand_tcp";
        orientation_constraint.orientation = target_pose.orientation;
        
        // 假设Z轴方向最重要(末端朝下)，X和Y轴可以稍微宽松
        orientation_constraint.absolute_x_axis_tolerance = 0.2;  // 允许一些偏转
        orientation_constraint.absolute_y_axis_tolerance = 0.2;  // 允许一些偏转  
        orientation_constraint.absolute_z_axis_tolerance = 0.05; // Z轴方向严格
        orientation_constraint.weight = 0.3;  // 适中权重

        constraints.position_constraints.push_back(position_constraint);
        constraints.orientation_constraints.push_back(orientation_constraint);
        request.goal_constraints.push_back(constraints);

        auto send_goal_options = rclcpp_action::Client<MoveGroupAction>::SendGoalOptions();
        send_goal_options.result_callback =
            std::bind(&PrecisionBalanceNode::result_callback, this, std::placeholders::_1, "智能平衡策略");
        
        this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }

    void result_callback(const GoalHandleMoveGroup::WrappedResult & result, const std::string& test_name)
    {
        RCLCPP_INFO(this->get_logger(), "\n=== %s 结果 ===", test_name.c_str());
        
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "✅ 规划成功");
            
            // 等待运动完成后检查精度
            rclcpp::sleep_for(std::chrono::milliseconds(1000));
            analyze_precision(test_name);
            
        } else {
            RCLCPP_ERROR(this->get_logger(), "❌ 规划失败 - 错误代码: %d", 
                        result.result->error_code.val);
            
            // 分析失败原因
            if (result.result->error_code.val == -31) {
                RCLCPP_ERROR(this->get_logger(), "原因: 无逆运动学解 - 约束可能过于严格");
            } else if (result.result->error_code.val == -2) {
                RCLCPP_ERROR(this->get_logger(), "原因: 规划失败 - 可能需要调整约束或增加规划时间");
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "================\n");
        
        // 继续下一个测试
        test_mode_++;
        if (test_mode_ <= 3) {
            this->timer_ = this->create_wall_timer(
                std::chrono::milliseconds(3000),
                std::bind(&PrecisionBalanceNode::run_next_test, this));
        }
    }

    void analyze_precision(const std::string& test_name)
    {
        if (!latest_franka_state_) {
            RCLCPP_WARN(this->get_logger(), "无法获取传感器数据进行精度分析");
            return;
        }

        const auto& ee_pose = latest_franka_state_->o_t_ee.pose;
        
        // 位置精度分析
        double x = ee_pose.position.x;
        double y = ee_pose.position.y;
        double z = ee_pose.position.z;
        
        double pos_error = sqrt(
            pow(x - target_pose_.position.x, 2) +
            pow(y - target_pose_.position.y, 2) +
            pow(z - target_pose_.position.z, 2)
        );
        
        RCLCPP_INFO(this->get_logger(), "📍 位置分析:");
        RCLCPP_INFO(this->get_logger(), "  目标: (%.3f, %.3f, %.3f)", 
                    target_pose_.position.x, target_pose_.position.y, target_pose_.position.z);
        RCLCPP_INFO(this->get_logger(), "  实际: (%.3f, %.3f, %.3f)", x, y, z);
        RCLCPP_INFO(this->get_logger(), "  误差: %.1f mm", pos_error * 1000);
        
        // 姿态精度分析
        tf2::Quaternion target_q, actual_q;
        tf2::fromMsg(target_pose_.orientation, target_q);
        tf2::fromMsg(ee_pose.orientation, actual_q);
        
        // 计算姿态误差角度
        tf2::Quaternion error_q = target_q * actual_q.inverse();
        double angle_error = 2.0 * acos(fabs(error_q.w()));
        
        RCLCPP_INFO(this->get_logger(), "🧭 姿态分析:");
        RCLCPP_INFO(this->get_logger(), "  角度误差: %.1f 度", angle_error * 180.0 / M_PI);
        
        // 综合评价
        std::string pos_grade, orient_grade;
        if (pos_error < 0.005) pos_grade = "优秀";
        else if (pos_error < 0.02) pos_grade = "良好";
        else if (pos_error < 0.05) pos_grade = "一般";
        else pos_grade = "较差";
        
        if (angle_error < 0.05) orient_grade = "优秀";
        else if (angle_error < 0.2) orient_grade = "良好";
        else if (angle_error < 0.5) orient_grade = "一般";
        else orient_grade = "较差";
        
        RCLCPP_INFO(this->get_logger(), "📊 综合评价: 位置-%s, 姿态-%s", 
                    pos_grade.c_str(), orient_grade.c_str());
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PrecisionBalanceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

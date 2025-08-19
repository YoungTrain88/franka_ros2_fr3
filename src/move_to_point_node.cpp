#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/position_constraint.hpp>
#include <moveit_msgs/msg/orientation_constraint.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>

// 定义一个 C++ 类，它继承自 rclcpp::Node
class MoveItClientNode : public rclcpp::Node
{
public:
    // 使用 using 关键字简化类型名称
    using MoveGroupAction = moveit_msgs::action::MoveGroup;
    using GoalHandleMoveGroup = rclcpp_action::ClientGoalHandle<MoveGroupAction>;

    // 构造函数
    explicit MoveItClientNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("move_to_point_node", options)
    {
        // 创建一个 MoveGroup Action 的客户端
        this->client_ptr_ = rclcpp_action::create_client<MoveGroupAction>(
            this,
            "/move_action");

        // 创建传感器数据订阅者
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&MoveItClientNode::joint_state_callback, this, std::placeholders::_1));

        franka_state_sub_ = this->create_subscription<franka_msgs::msg::FrankaRobotState>(
            "/franka_robot_state_broadcaster/robot_state", 10,
            std::bind(&MoveItClientNode::franka_state_callback, this, std::placeholders::_1));

        // 创建一个定时器，每 5 秒触发一次 send_goal 函数
        this->timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5000),
            std::bind(&MoveItClientNode::send_goal, this));
    }

    // 发送运动目标的函数
    void send_goal()
    {
        // 取消定时器，确保这个函数只执行一次
        this->timer_->cancel();

        // 首先打印当前机器人位置作为参考
        print_current_robot_pose();

        // 等待 Action 服务器上线
        if (!this->client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            rclcpp::shutdown();
            return;
        }

        // 创建一个 Action 目标
        auto goal_msg = MoveGroupAction::Goal();
        auto& request = goal_msg.request;

        // 设置规划组和规划器参数 (修正为 fr3_arm)
        request.group_name = "fr3_arm";
        //request.pipeline_id = "ompl";
        request.planner_id = "RRTConnectkConfigDefault";
        request.allowed_planning_time = 10.0;
        request.max_velocity_scaling_factor = 0.1; //降低速度以提高精度
        request.max_acceleration_scaling_factor = 0.1; //降低加速度以提高精度

        // --- 关键补充：将起始状态设置为当前机器人的状态 ---
        request.start_state.is_diff = true;

        // --- 设置目标位姿 ---
        geometry_msgs::msg::Pose target_pose;
        // 修改为更合理和可达的位置
        target_pose.position.x = 0.4;   // 前方40cm
        target_pose.position.y = 0.0;   // 中央位置  
        target_pose.position.z = 0.4;   // 高度40cm（相对于base）
        
        // 使用 tf2 将欧拉角 (Roll, Pitch, Yaw) 转换为四元数
        tf2::Quaternion q;
        q.setRPY(-M_PI, 0.0, 0.0); // 末端朝下，不旋转
        target_pose.orientation = tf2::toMsg(q);
        
        // 存储目标位姿以便后续打印
        target_pose_ = target_pose;
        
        // 打印目标位置信息
        print_target_pose();
        
        // 创建位置约束 (修正为 fr3 连杆)
        moveit_msgs::msg::PositionConstraint pcm;
        pcm.header.frame_id = "fr3_link0";
        pcm.link_name = "fr3_hand_tcp";
        pcm.constraint_region.primitive_poses.push_back(target_pose);
        pcm.weight = 1.0;

        // 创建姿态约束 (修正为 fr3 连杆) - 放宽容差
        moveit_msgs::msg::OrientationConstraint ocm;
        ocm.header.frame_id = "fr3_link0";
        ocm.link_name = "fr3_hand_tcp";//此处考虑到夹爪的补偿不使用fr_link8##
        ocm.orientation = target_pose.orientation;
        ocm.absolute_x_axis_tolerance = 0.1;//放宽容差到0.1弧度 (~5.7度)
        ocm.absolute_y_axis_tolerance = 0.1;
        ocm.absolute_z_axis_tolerance = 0.1;
        ocm.weight = 0.5; // 降低姿态约束权重

        // --- 将约束添加到目标中 (修正部分) ---
        moveit_msgs::msg::Constraints constraints;
        constraints.position_constraints.push_back(pcm);
        constraints.orientation_constraints.push_back(ocm);
        request.goal_constraints.push_back(constraints);

        RCLCPP_INFO(this->get_logger(), "Sending goal request...");

        // 设置回调函数
        auto send_goal_options = rclcpp_action::Client<MoveGroupAction>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&MoveItClientNode::goal_response_callback, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&MoveItClientNode::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&MoveItClientNode::result_callback, this, std::placeholders::_1);
        
        // 异步发送目标
        this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }

private:
    rclcpp_action::Client<MoveGroupAction>::SharedPtr client_ptr_;
    rclcpp::TimerBase::SharedPtr timer_;
    geometry_msgs::msg::Pose target_pose_; // 存储目标位姿
    
    // 传感器订阅者
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr franka_state_sub_;
    
    // 最新的传感器数据
    sensor_msgs::msg::JointState::SharedPtr latest_joint_state_;
    franka_msgs::msg::FrankaRobotState::SharedPtr latest_franka_state_;
    
    // 传感器回调函数
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        latest_joint_state_ = msg;
    }
    
    void franka_state_callback(const franka_msgs::msg::FrankaRobotState::SharedPtr msg)
    {
        latest_franka_state_ = msg;
    }
    
    // 读取实时传感器数据获取末端位置
    void read_real_time_end_effector_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 实时传感器数据读取 ===");
        
        // 方法1: 通过 Franka 状态话题获取
        if (latest_franka_state_) {
            RCLCPP_INFO(this->get_logger(), "--- Franka 传感器实时数据 ---");
            
            // Franka 状态中包含末端执行器位置 (o_t_ee 是 PoseStamped)
            const auto& ee_pose = latest_franka_state_->o_t_ee.pose;
            
            // 从 Pose 消息提取位置
            double x = ee_pose.position.x;
            double y = ee_pose.position.y;
            double z = ee_pose.position.z;
            
            RCLCPP_INFO(this->get_logger(), "Franka传感器位置: x=%.3f, y=%.3f, z=%.3f", x, y, z);
            
            // 计算位置误差
            double franka_pos_error = sqrt(
                pow(x - target_pose_.position.x, 2) +
                pow(y - target_pose_.position.y, 2) +
                pow(z - target_pose_.position.z, 2)
            );
            
            RCLCPP_INFO(this->get_logger(), "Franka传感器位置误差: %.4f m", franka_pos_error);
            RCLCPP_INFO(this->get_logger(), "X轴误差: %.4f m", x - target_pose_.position.x);
            RCLCPP_INFO(this->get_logger(), "Y轴误差: %.4f m", y - target_pose_.position.y);
            RCLCPP_INFO(this->get_logger(), "Z轴误差: %.4f m", z - target_pose_.position.z);
            
            // 精度评估
            if (franka_pos_error < 0.01) {
                RCLCPP_INFO(this->get_logger(), "✅ 精度优秀 (误差 < 1cm)");
            } else if (franka_pos_error < 0.05) {
                RCLCPP_INFO(this->get_logger(), "✅ 精度良好 (误差 < 5cm)");
            } else if (franka_pos_error < 0.1) {
                RCLCPP_WARN(this->get_logger(), "⚠️  精度一般 (误差 < 10cm)");
            } else {
                RCLCPP_ERROR(this->get_logger(), "❌ 精度较差 (误差 > 10cm)");
            }
            
            // 显示姿态信息
            RCLCPP_INFO(this->get_logger(), "--- 姿态信息 ---");
            RCLCPP_INFO(this->get_logger(), "实际姿态 (四元数): x=%.3f, y=%.3f, z=%.3f, w=%.3f", 
                        ee_pose.orientation.x, ee_pose.orientation.y, 
                        ee_pose.orientation.z, ee_pose.orientation.w);
            
            // 转换四元数为欧拉角
            tf2::Quaternion q;
            tf2::fromMsg(ee_pose.orientation, q);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            
            RCLCPP_INFO(this->get_logger(), "实际姿态 (欧拉角): roll=%.3f, pitch=%.3f, yaw=%.3f", 
                        roll, pitch, yaw);
            
            // 显示其他有用的实时数据
            RCLCPP_INFO(this->get_logger(), "--- 力/力矩传感器数据 ---");
            const auto& wrench = latest_franka_state_->o_f_ext_hat_k.wrench;
            RCLCPP_INFO(this->get_logger(), "末端执行器力: Fx=%.2f, Fy=%.2f, Fz=%.2f N", 
                        wrench.force.x, wrench.force.y, wrench.force.z);
                        
            RCLCPP_INFO(this->get_logger(), "末端执行器力矩: Mx=%.3f, My=%.3f, Mz=%.3f Nm", 
                        wrench.torque.x, wrench.torque.y, wrench.torque.z);
                        
        } else {
            RCLCPP_WARN(this->get_logger(), "尚未接收到 Franka 状态数据");
        }
        
        // 方法2: 通过关节状态话题
        if (latest_joint_state_) {
            RCLCPP_INFO(this->get_logger(), "--- 实时关节状态 ---");
            RCLCPP_INFO(this->get_logger(), "最新关节状态时间戳: %d.%d", 
                        latest_joint_state_->header.stamp.sec,
                        latest_joint_state_->header.stamp.nanosec);
                        
            RCLCPP_INFO(this->get_logger(), "当前关节位置:");
            for (size_t i = 0; i < latest_joint_state_->name.size() && i < latest_joint_state_->position.size(); ++i) {
                RCLCPP_INFO(this->get_logger(), "%s: %.4f rad", 
                            latest_joint_state_->name[i].c_str(), 
                            latest_joint_state_->position[i]);
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "尚未接收到关节状态数据");
        }
        
        RCLCPP_INFO(this->get_logger(), "================");
    }
    
    // 打印当前机器人位置作为参考
    void print_current_robot_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 当前机器人位置（运动前）===");
        
        // 等待一下传感器数据
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        
        if (latest_franka_state_) {
            const auto& current_pose = latest_franka_state_->o_t_ee.pose;
            RCLCPP_INFO(this->get_logger(), "当前位置: x=%.3f, y=%.3f, z=%.3f", 
                        current_pose.position.x, current_pose.position.y, current_pose.position.z);
            
            // 转换四元数为欧拉角
            tf2::Quaternion q;
            tf2::fromMsg(current_pose.orientation, q);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            
            RCLCPP_INFO(this->get_logger(), "当前姿态 (欧拉角): roll=%.3f, pitch=%.3f, yaw=%.3f", 
                        roll, pitch, yaw);
        } else {
            RCLCPP_WARN(this->get_logger(), "无法获取当前机器人位置，传感器数据未就绪");
        }
        RCLCPP_INFO(this->get_logger(), "==========================================");
    }
    
    // 打印目标位姿信息
    void print_target_pose()
    {
        RCLCPP_INFO(this->get_logger(), "=== 目标位姿信息 ===");
        RCLCPP_INFO(this->get_logger(), "目标位置: x=%.3f, y=%.3f, z=%.3f", 
                    target_pose_.position.x, target_pose_.position.y, target_pose_.position.z);
        
        // 将四元数转换为欧拉角以便理解
        tf2::Quaternion q;
        tf2::fromMsg(target_pose_.orientation, q);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        
        RCLCPP_INFO(this->get_logger(), "目标姿态 (欧拉角): roll=%.3f, pitch=%.3f, yaw=%.3f", 
                    roll, pitch, yaw);
        RCLCPP_INFO(this->get_logger(), "目标姿态 (四元数): x=%.3f, y=%.3f, z=%.3f, w=%.3f", 
                    target_pose_.orientation.x, target_pose_.orientation.y, 
                    target_pose_.orientation.z, target_pose_.orientation.w);
        RCLCPP_INFO(this->get_logger(), "==================");
    }
    
    // 打印最终位姿信息
    void print_final_pose(const std::shared_ptr<const MoveGroupAction::Result> result)
    {
        RCLCPP_INFO(this->get_logger(), "=== 运动执行结果 ===");
        
        if (result->planned_trajectory.joint_trajectory.points.empty()) {
            RCLCPP_WARN(this->get_logger(), "轨迹为空，无法获取最终位姿");
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "规划成功完成！");
        RCLCPP_INFO(this->get_logger(), "规划时间: %.3f 秒", result->planning_time);
        RCLCPP_INFO(this->get_logger(), "错误代码: %d", result->error_code.val);
        
        // 从关节轨迹获取最终关节位置
        const auto& joint_trajectory = result->planned_trajectory.joint_trajectory;
        if (!joint_trajectory.points.empty()) {
            const auto& final_point = joint_trajectory.points.back();
            RCLCPP_INFO(this->get_logger(), "=== 最终关节位置 ===");
            for (size_t i = 0; i < joint_trajectory.joint_names.size() && i < final_point.positions.size(); ++i) {
                RCLCPP_INFO(this->get_logger(), "%s: %.4f rad", 
                            joint_trajectory.joint_names[i].c_str(), 
                            final_point.positions[i]);
            }
        }
        
        // 检查是否有多自由度路径（末端执行器位姿）
        if (!result->planned_trajectory.multi_dof_joint_trajectory.points.empty()) {
            const auto& final_point = result->planned_trajectory.multi_dof_joint_trajectory.points.back();
            if (!final_point.transforms.empty()) {
                const auto& final_transform = final_point.transforms[0];
                
                RCLCPP_INFO(this->get_logger(), "=== 预期最终位姿 (从轨迹) ===");
                RCLCPP_INFO(this->get_logger(), "最终位置: x=%.3f, y=%.3f, z=%.3f", 
                            final_transform.translation.x, 
                            final_transform.translation.y, 
                            final_transform.translation.z);
                
                // 转换四元数为欧拉角
                tf2::Quaternion q;
                q.setX(final_transform.rotation.x);
                q.setY(final_transform.rotation.y);
                q.setZ(final_transform.rotation.z);
                q.setW(final_transform.rotation.w);
                
                double roll, pitch, yaw;
                tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
                
                RCLCPP_INFO(this->get_logger(), "最终姿态 (欧拉角): roll=%.3f, pitch=%.3f, yaw=%.3f", 
                            roll, pitch, yaw);
                RCLCPP_INFO(this->get_logger(), "最终姿态 (四元数): x=%.3f, y=%.3f, z=%.3f, w=%.3f", 
                            final_transform.rotation.x, final_transform.rotation.y, 
                            final_transform.rotation.z, final_transform.rotation.w);
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "=== 位置精度分析 ===");
            RCLCPP_INFO(this->get_logger(), "多自由度轨迹为空，无法直接获取末端位姿");
            RCLCPP_INFO(this->get_logger(), "建议使用 TF2 或 MoveIt 的 getCurrentPose() 来获取实际末端位置");
        }
        
        RCLCPP_INFO(this->get_logger(), "================");
    }
    
    // 错误分析函数
    void print_error_analysis(int error_code)
    {
        RCLCPP_INFO(this->get_logger(), "=== 错误分析 ===");
        
        switch(error_code) {
            case -1:
                RCLCPP_ERROR(this->get_logger(), "FAILURE: 一般性错误");
                break;
            case 1:
                RCLCPP_INFO(this->get_logger(), "SUCCESS: 成功");
                break;
            case -2:
                RCLCPP_ERROR(this->get_logger(), "PLANNING_FAILED: 规划失败");
                RCLCPP_ERROR(this->get_logger(), "建议: 尝试调整目标位置或增加规划时间");
                break;
            case -31:
                RCLCPP_ERROR(this->get_logger(), "NO_IK_SOLUTION: 无逆运动学解");
                RCLCPP_ERROR(this->get_logger(), "建议: 目标位置可能超出机器人工作空间或存在奇异点");
                break;
            case -12:
                RCLCPP_ERROR(this->get_logger(), "GOAL_IN_COLLISION: 目标处于碰撞");
                break;
            case -13:
                RCLCPP_ERROR(this->get_logger(), "GOAL_VIOLATES_PATH_CONSTRAINTS: 目标违反路径约束");
                break;
            case -14:
                RCLCPP_ERROR(this->get_logger(), "GOAL_CONSTRAINTS_VIOLATED: 目标约束被违反");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "未知错误代码: %d", error_code);
                break;
        }
        
        RCLCPP_INFO(this->get_logger(), "================");
    }

    // 服务器响应回调
    void goal_response_callback(const GoalHandleMoveGroup::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
        } else {
            RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    // 过程反馈回调
    void feedback_callback(
        GoalHandleMoveGroup::SharedPtr,
        const std::shared_ptr<const MoveGroupAction::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(), "Feedback received: %s", feedback->state.c_str());
    }

    // 最终结果回调
    void result_callback(const GoalHandleMoveGroup::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Goal succeeded!");
                // 打印最终位姿信息
                print_final_pose(result.result);
                
                // 等待一小段时间让传感器数据稳定，然后读取实时位置
                rclcpp::sleep_for(std::chrono::milliseconds(500));
                read_real_time_end_effector_pose();
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal was aborted. Error code: %d", result.result->error_code.val);
                print_error_analysis(result.result->error_code.val);
                return;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
                return;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                return;
        }
        rclcpp::shutdown();
    }
};

// 主函数
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MoveItClientNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


// pose_goal_node.cpp (健壮版本)

// --- 1. 头文件包含 (Header Includes) ---
// 作用：引入程序所依赖的库和功能。

#include <memory> 
// [来源] C++标准库 (<memory>)
// [内容] 提供了C++的智能指针功能，如 std::shared_ptr, std::make_shared, std::enable_shared_from_this。
// [作用] 在ROS 2中，节点通常由智能指针管理，以实现自动的内存回收，避免内存泄漏。

#include <rclcpp/rclcpp.hpp>
// [来源] ROS 2 C++客户端库 (rclcpp)
// [内容] 这是编写ROS 2 C++节点最核心的头文件。
// [作用] 提供了创建节点(Node)、执行器(spin)、定时器(Timer)、日志(RCLCPP_INFO)等所有基础功能。

#include <thread>
// [来源] C++标准库 (<thread>)
// [内容] 提供了与线程相关的功能。
// [作用] 这里用来调用 std::this_thread::sleep_for，让当前线程暂停一段时间。

#include <moveit/move_group_interface/move_group_interface.h>
// [来源] MoveIt库 (moveit)
// [内容] 声明了 MoveGroupInterface 类。
// [作用] 这是与MoveIt交互最常用、最便捷的C++接口类，提供了设置目标、规划、执行等高级API。

#include <tf2/LinearMath/Quaternion.h>
// [来源] TF2 (Transform Library v2) 数学库
// [内容] 声明了 tf2::Quaternion 类。
// [作用] 提供了一个四元数对象，可以方便地通过欧拉角（翻滚、俯仰、偏航角）来设置姿态，比直接操作四元数的x,y,z,w值更直观。

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// [来源] TF2 与 ROS 2 消息类型的转换库
// [内容] 提供了一系列转换函数。
// [作用] 用于在TF2的数学对象（如 tf2::Quaternion）和ROS 2的消息类型（如 geometry_msgs::msg::Quaternion）之间进行转换。


// --- 2. 命名空间别名 (Namespace Alias) ---

// 使用别名，让代码更清晰
using moveit::planning_interface::MoveGroupInterface;
// [来源] C++ `using` 声明
// [内容] 为 `moveit::planning_interface::MoveGroupInterface` 这个很长的类型名创建了一个简短的别名 `MoveGroupInterface`。
// [作用] 简化代码。后续可以直接写 `MoveGroupInterface`，而不需要写完整冗长的全名。


// --- 3. 类定义 (Class Definition) ---

// 定义一个名为 PoseGoalNode 的类，它通过公有继承(public)的方式成为了一个 rclcpp::Node。
// 这意味着 PoseGoalNode 不仅有我们自己定义的功能，还拥有了ROS 2节点的所有功能（如创建定时器、发布者等）。
class PoseGoalNode : public rclcpp::Node
{
public: // public访问修饰符，表示接下来的成员可以被外部访问。
    
    // --- 3.1 构造函数 (Constructor) ---
    // 当创建 PoseGoalNode 对象时，此函数会自动被调用。
    PoseGoalNode() : Node("pose_goal_node")
    {
        // [来源] PoseGoalNode类自身
        // [内容] `: Node("pose_goal_node")` 是一个成员初始化列表。
        // [作用] 它在执行构造函数体 `{}` 之前，先调用父类 rclcpp::Node 的构造函数，并传递 "pose_goal_node" 作为节点名称。

        // [来源] rclcpp 库 (RCLCPP_INFO宏)
        // [内容] 一个用于打印“信息”级别日志的宏。
        // [作用] `this->get_logger()` 获取当前节点的日志记录器，然后将字符串打印到控制台和ROS 2的日志系统中。
        RCLCPP_INFO(this->get_logger(), "节点已启动，准备在1秒后执行运动规划...");

        // 使用单次定时器。这可以确保节点的构造和初始化完全结束后，再执行我们的运动规划逻辑。
        // 这是ROS 2中一个非常健壮的设计模式，可以避免很多时序问题。
        
        // [来源] rclcpp::Node 类
        // [内容] 调用从父类 rclcpp::Node 继承来的 create_wall_timer 成员函数。
        // [作用] 创建一个基于系统时间（Wall clock）的定时器。
        timer_ = this->create_wall_timer(
            // [来源] C++标准库 (<chrono>)
            // [内容] 创建一个表示1秒钟的时间段对象。
            // [作用] 这是定时器的第一个参数：触发周期。
            std::chrono::seconds(1),

            // [来源] C++标准库 (<functional>)
            // [内容] 使用 std::bind 创建一个可调用对象（函数对象）。
            // [作用] 这是定时器的第二个参数：回调函数。它将成员函数 `&PoseGoalNode::run_planning` 与当前对象实例 `this` 绑定在一起。当定时器触发时，就会执行 `this->run_planning()`。
            std::bind(&PoseGoalNode::run_planning, this));
    }

private: // private访问修饰符，表示接下来的成员只能被本类的成员函数访问。
    
    // --- 3.2 核心逻辑成员函数 (Core Logic Member Function) ---
    // 这个函数将在定时器触发时被调用。
    void run_planning()
    {
        // [来源] rclcpp::TimerBase 类
        // [内容] `this->timer_` 是我们保存定时器的成员变量（一个智能指针），`->cancel()` 调用了定时器对象的 `cancel` 方法。
        // [作用] 立即取消定时器，确保 `run_planning` 函数只被执行一次，实现“一次性定时器”的效果。
        this->timer_->cancel();

        // [来源] rclcpp 库
        // [作用] 打印日志，告知用户当前进度。
        RCLCPP_INFO(this->get_logger(), "定时器触发，开始初始化MoveGroupInterface...");

        // --- 1. 初始化 MoveGroupInterface ---
        // 我们将节点接口(this)和规划组名称传递给它
        // 注意：MoveGroupInterface的构造函数会阻塞，直到成功连接到move_group节点
        
        // [来源] MoveIt库 (`moveit/move_group_interface/move_group_interface.h`)
        // [内容] `auto` 自动推导出变量类型为 `MoveGroupInterface`。
        // [作用] 创建一个 `MoveGroupInterface` 类的实例，命名为 `move_group_interface`。
        //     - 第一个参数 `shared_from_this()`: [来自C++ <memory> 和 rclcpp::Node] 安全地获取一个指向当前节点对象的共享指针(`std::shared_ptr`)，并把它传递给MoveIt接口，让MoveIt知道要使用哪个ROS 2节点进行通信。
        //     - 第二个参数 `"fr3_arm"`: [来自用户配置] 一个字符串，指定了要控制的机械臂规划组的名称（这个名称在MoveIt的配置文件中定义）。
        auto move_group_interface = MoveGroupInterface(shared_from_this(), "fr3_arm");

        // --- 2. 设定目标位姿 ---

        // [来源] ROS 2消息类型 (`geometry_msgs`)
        // [内容] `geometry_msgs::msg::Pose` 是一个ROS标准消息结构体。
        // [作用] 声明一个名为 `target_pose` 的变量，用来存储目标位姿（包含位置和姿态）。
        geometry_msgs::msg::Pose target_pose;
        
        // [来源] geometry_msgs::msg::Pose 结构体
        // [作用] 设置 `target_pose` 变量中 `position` 成员的 `x`, `y`, `z` 分量，单位通常是米。
        target_pose.position.x = 0.4;
        target_pose.position.y = 0.1;
        target_pose.position.z = 0.5;

        // [来源] TF2数学库 (`tf2/LinearMath/Quaternion.h`)
        // [作用] 声明一个名为 `q` 的四元数对象，用于方便地设置姿态。
        tf2::Quaternion q;
        
        // [来源] tf2::Quaternion 类
        // [内容] 调用四元数对象 `q` 的 `setRPY` 成员函数。
        // [作用] 通过翻滚(Roll)、俯仰(Pitch)、偏航(Yaw)三个欧拉角（单位：弧度）来设定姿态。这里设定Roll为π（180度）。
        q.setRPY(3.14, 0.0, 0.0); // Roll: 180度, Pitch: 0, Yaw: 0
        
        // [来源] TF2转换库 (`tf2_geometry_msgs/tf2_geometry_msgs.hpp`)
        // [内容] `tf2::toMsg` 是一个转换函数。
        // [作用] 将数学库中的 `tf2::Quaternion` 对象 `q` 转换为ROS消息格式的 `geometry_msgs::msg::Quaternion`，并赋值给 `target_pose` 的 `orientation` 成员。
        target_pose.orientation = tf2::toMsg(q);

        RCLCPP_INFO(this->get_logger(), "目标位姿设定完毕。");
        
        // [来源] MoveGroupInterface 类
        // [内容] 调用 `move_group_interface` 对象的 `setPoseTarget` 成员函数。
        // [作用] 将我们刚刚定义好的 `target_pose` 设置为MoveIt的运动规划目标。
        move_group_interface.setPoseTarget(target_pose);

        // --- 3. 规划与执行 ---
        RCLCPP_INFO(this->get_logger(), "开始规划路径...");

        // [来源] MoveGroupInterface 类
        // [内容] `MoveGroupInterface::Plan` 是一个定义在 `MoveGroupInterface` 类内部的类型。
        // [作用] 声明一个名为 `my_plan` 的变量，它将用来存储规划成功后的运动轨迹。
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        
        // [来源] C++语言 (`bool`), MoveGroupInterface 类, moveit::core 库
        // [作用] 这一整行完成了规划并检查是否成功。
        // 1. `move_group_interface.plan(my_plan)`: 调用 `plan` 函数，这是一个阻塞函数，它请求MoveIt进行路径规划，并将结果存入 `my_plan`。
        // 2. `== moveit::core::MoveItErrorCode::SUCCESS`: `plan` 函数会返回一个状态码，这里将其与表示成功的状态码 `SUCCESS` 进行比较。
        // 3. `bool success = ...`: 将比较的结果（`true` 或 `false`）存储在布尔变量 `success` 中。
        bool success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        // [来源] C++语言 (`if/else`)
        // [作用] 根据 `success` 变量的值，决定是执行规划还是报告失败。
        if (success) {
            RCLCPP_INFO(this->get_logger(), "规划成功！开始执行...");
            // [来源] MoveGroupInterface 类
            // [内容] 调用 `execute` 成员函数。
            // [作用] 将已经规划好的轨迹 `my_plan` 发送给机器人控制器去执行。这同样是一个阻塞函数，它会一直等到机器人运动完成。
            move_group_interface.execute(my_plan);
        } else {
            // [来源] rclcpp 库 (RCLCPP_ERROR宏)
            // [作用] 打印“错误”级别的日志。
            RCLCPP_ERROR(this->get_logger(), "路径规划失败！");
        }
        
        // 任务完成，关闭节点
        RCLCPP_INFO(this->get_logger(), "任务完成，节点将在2秒后关闭。");

        // [来源] C++标准库 (<thread>)
        // [内容] `std::this_thread::sleep_for` 是一个静态函数。
        // [作用] 让当前线程休眠2秒钟。目的是为了留出时间让用户看到上面的"任务完成"日志，否则程序可能立即退出。
        std::this_thread::sleep_for(std::chrono::seconds(2));
        
        // [来源] rclcpp 库
        // [内容] `rclcpp::shutdown` 是一个静态函数。
        // [作用] 向整个ROS 2系统发送关闭信号。这个调用会导致 `main` 函数中的 `rclcpp::spin(node)` 停止阻塞并返回，从而让程序正常结束。
        rclcpp::shutdown();
    }

    // --- 3.3 成员变量 (Member Variable) ---
    // [来源] rclcpp 库
    // [内容] `rclcpp::TimerBase::SharedPtr` 是 `std::shared_ptr<rclcpp::TimerBase>` 的别名。
    // [作用] 声明一个名为 `timer_` 的成员变量，它是一个指向定时器对象的共享指针。用于存储我们创建的定时器，以便后续可以取消它。
    //         变量名以`_`结尾是许多C++编码风格中表示私有成员变量的惯例。
    rclcpp::TimerBase::SharedPtr timer_;
};


// --- 4. 主函数 (Main Function) ---

// [来源] C++语言
// [内容] C++程序的入口点。
int main(int argc, char* argv[])
{
    // [来源] rclcpp 库
    // [作用] 初始化ROS 2 C++客户端库。这是所有ROS 2 C++程序必须首先调用的函数。
    rclcpp::init(argc, argv);
    
    // 创建并旋转我们的健壮节点
    
    // [来源] C++标准库 (<memory>) 和我们自己定义的 PoseGoalNode 类
    // [内容] 使用 `std::make_shared` 函数创建一个 `PoseGoalNode` 类的对象，并用一个 `std::shared_ptr` 来管理它。
    // [作用] 安全、高效地在堆上创建我们的节点对象。
    auto node = std::make_shared<PoseGoalNode>();
    
    // [来源] rclcpp 库
    // [内容] `rclcpp::spin` 是一个阻塞函数。
    // [作用] "旋转"节点，意思是让节点进入一个循环等待状态，使其能够处理各种事件，比如定时器触发、消息到达等。程序会停留在这里，直到 `rclcpp::shutdown()` 被调用。
    rclcpp::spin(node);
    
    // rclcpp::shutdown() 会在节点内部被调用
    
    // [来源] C++语言
    // [作用] 程序正常退出，返回0。
    return 0;
}
// check_params.cpp

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    // 创建一个简单的诊断节点
    auto node = rclcpp::Node::make_shared("parameter_checker_node");
    auto logger = node->get_logger();

    RCLCPP_INFO(logger, "诊断节点已启动。");

    // 创建一个同步参数客户端，专门用来查询 /move_group 节点的参数
    auto params_client = std::make_shared<rclcpp::SyncParametersClient>(node, "/move_group");

    // 1. 等待 /move_group 的参数服务上线，我们给它最多15秒的时间
    RCLCPP_INFO(logger, "正在等待 /move_group 的参数服务...");
    if (!params_client->wait_for_service(15s)) {
        RCLCPP_ERROR(logger, "等待超时！/move_group 的参数服务未在15秒内启动。请确认moveit.launch.py是否已成功运行。");
        rclcpp::shutdown();
        return 1;
    }
    RCLCPP_INFO(logger, "/move_group 参数服务已连接。");

    // 2. 定义我们要检查的关键参数列表
    std::vector<std::string> params_to_check = {
        "robot_description",
        "robot_description_semantic"
    };

    bool all_found = true;

    // 3. 逐个检查参数是否存在
    for (const auto& param_name : params_to_check) {
        if (params_client->has_parameter(param_name)) {
            RCLCPP_INFO(logger, "✅ 成功找到参数: '%s'", param_name.c_str());
        } else {
            RCLCPP_ERROR(logger, "❌ 失败！未找到参数: '%s'", param_name.c_str());
            all_found = false;
        }
    }

    // 4. 打印最终诊断结果
    RCLCPP_INFO(logger, "-----------------------------------------");
    if (all_found) {
        RCLCPP_INFO(logger, "✅✅✅ 诊断成功: 所有关键参数均已找到！通信层没有问题。");
    } else {
        RCLCPP_ERROR(logger, "❌❌❌ 诊断失败: 节点无法找到一个或多个关键参数。这表明存在底层通信或时序问题。");
    }
    RCLCPP_INFO(logger, "-----------------------------------------");

    rclcpp::shutdown();
    return 0;
}

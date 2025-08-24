# My Franka Scripts (Python Implementation)

这个包包含了Franka FR3机械臂的Python控制脚本，是对应C++控制器包的Python实现版本。

## 功能特性

### 1. 基础运动控制
- `simple_move_to_point_node.py`: 简化的点到点运动，具有优秀的位置精度（约1.4cm）
- `move_to_point_node.py`: 完整的点到点运动实现
- `move_to_point_fixed.py`: 修复版的点到点运动

### 2. 高级操作序列
- `pick_and_place_node.py`: **完整的抓取和释放序列**
  - ✅ 移动到指定抓取位置（精度: ~1.6cm）
  - ✅ 收紧夹爪到5cm距离
  - ✅ 移动到默认起始点（关节精度: 平均0.49°）
  - ✅ 缓慢松开夹爪
  - 🎯 双重精度检查系统（笛卡尔坐标 + 关节角度）

### 3. 轨迹绘制
- `draw_square.py`: 绘制方形轨迹
- `draw_square_cartesian.py`: 笛卡尔空间方形轨迹

## 技术实现

### 依赖项
- **ROS2 Humble**: 核心框架
- **MoveIt2**: 运动规划 (`moveit_msgs.action.MoveGroup`)
- **Franka Messages**: 夹爪控制 (`franka_msgs.action.Move`)
- **其他**: `rclpy`, `scipy`, `tf2_geometry_msgs`

### 精度特性
- **抓取位置精度**: 1.4-1.6cm（笛卡尔坐标）
- **关节空间精度**: 平均0.49°，最大0.67°
- **运动规划**: 支持位置约束和方向约束
- **夹爪控制**: 精确的开合控制（5-8cm范围）

### 对比C++版本优势
- 更简洁的代码结构
- 更容易的调试和修改
- 丰富的状态信息输出
- 双重精度验证系统

## 使用方法

### 1. 构建包
```bash
cd /path/to/your/workspace
colcon build --packages-select my_franka_scripts
source install/setup.bash
```

### 2. 运行基础运动
```bash
# 简单点到点运动
ros2 run my_franka_scripts simple_move_to_point_node.py

# 完整点到点运动
ros2 run my_franka_scripts move_to_point_node.py
```

### 3. 运行抓取释放序列
```bash
# 完整的pick-and-place操作
ros2 run my_franka_scripts pick_and_place_node.py
```

### 4. 轨迹绘制
```bash
# 绘制方形
ros2 run my_franka_scripts draw_square.py
```

## 系统要求

- Franka FR3机械臂
- ROS2 Humble
- MoveIt2
- Franka ROS2包
- Python 3.10+

## 作者

YoungTrain88

## 许可证

与Franka ROS2项目保持一致

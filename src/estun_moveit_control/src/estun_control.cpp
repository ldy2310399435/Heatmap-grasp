/************* 功能：实现控制规划程序部分 *******************/

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <memory>
#include <rclcpp_action/client.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <fstream>  // 文件操作
#include <iomanip>  // 输出格式控制
#include <chrono>   // 时间相关功能
#include <geometry_msgs/msg/pose.hpp>  // 笛卡尔位姿
#include <geometry_msgs/msg/point_stamped.hpp>  // 木块3D坐标消息类型
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // TF转换
#include <thread>   // 多线程支持
#include <atomic>   // 原子操作
#include <termios.h> // 终端控制
#include <unistd.h>  // UNIX标准函数
#include <stdio.h>   // 标准输入输出
#include <std_msgs/msg/u_int8.hpp>
// Eigen库（处理矩阵变换）
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>

using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
using GoalHandleExecuteTrajectory = rclcpp_action::ClientGoalHandle<ExecuteTrajectory>;

class CartesianTrajectoryPlanner : public rclcpp::Node
{
public:
    CartesianTrajectoryPlanner() 
    : Node("cartesian_trajectory_planner"),  // 节点名称
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),  // TF缓冲区
      tf_listener_(*tf_buffer_),  // TF监听器
      move_group_(
          std::shared_ptr<rclcpp::Node>(std::move(this)),  // MoveIt运动组
          "manipulator",  // 机械臂组名称
          tf_buffer_),
      print_cartesian_running_(false),  // 打印线程标志
      keyboard_running_(false),         // 键盘线程标志
      has_joint_states_(false),         // 关节状态接收标志
      has_block_point_(false)           // 木块坐标接收标志
    {
        // 初始化固定变换矩阵
        initFixedTransform();

        // 订阅关节状态话题
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                this->jointStateCallback(msg);
            });

        // 订阅黄色木块中心点3D坐标
        block_center_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
            "yellow_block_center", 10,
            [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
                this->blockCenterCallback(msg);
            });

        // 创建/float_input话题发布者
        float_input_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/float_input", 10);

        // 创建/msc_io_input话题发布者
        msc_io_input_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/msc_io_input", 10);

        // 初始化动作客户端
        action_client_ = rclcpp_action::create_client<ExecuteTrajectory>(
            this, "/execute_trajectory");

        // 设置MoveGroup参数
        move_group_.setPlannerId("RTConnectkConfigDefault");
        move_group_.setPlanningTime(10.0);  // 规划时间限制(秒)
        move_group_.setNumPlanningAttempts(50);  // 规划尝试次数
        move_group_.setMaxVelocityScalingFactor(0.1);  // 速度缩放因子
        move_group_.setMaxAccelerationScalingFactor(0.1);  // 加速度缩放因子
        move_group_.setGoalPositionTolerance(0.005);  // 位置容差5mm
        move_group_.setGoalOrientationTolerance(0.05); // 姿态容差

        // 关节名称
        joint_names_ = {"Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"};

        RCLCPP_INFO(this->get_logger(), "笛卡尔空间轨迹规划器初始化完成");
        
        // 等待关节状态数据
        waitForJointStates();
        
        // 启动笛卡尔坐标打印线程
        startCartesianPositionPrinting();
        
        // 启动键盘控制线程
        startKeyboardControl();
    }

    ~CartesianTrajectoryPlanner() {
        // 停止打印线程
        stopCartesianPositionPrinting();
        // 停止键盘控制线程
        stopKeyboardControl();
    }

    // 等待关节状态数据
    void waitForJointStates() {
        RCLCPP_INFO(this->get_logger(), "等待关节状态数据...");
        
        auto start_time = this->now();
        while (rclcpp::ok() && !has_joint_states_) {
            if ((this->now() - start_time).seconds() > 10.0) {
                RCLCPP_WARN(this->get_logger(), "等待关节状态超时，可能未发布/joint_states话题");
                break;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }
        
        if (has_joint_states_) {
            RCLCPP_INFO(this->get_logger(), "成功接收到关节状态数据");
        }
    }

    // 规划并发送笛卡尔空间轨迹
    void planAndSendCartesianTrajectory(const geometry_msgs::msg::Pose& target_pose)
    {
        if (!has_joint_states_) {
            RCLCPP_ERROR(this->get_logger(), "无法规划轨迹：未收到关节状态数据");
            return;
        }

        // 设置目标位姿
        move_group_.setPoseTarget(target_pose);

        // 规划轨迹
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        // 使用路径点方法规划
        planCartesianPath(target_pose);
    }

    // 获取当前末端笛卡尔坐标
    geometry_msgs::msg::PoseStamped getCurrentEndEffectorPose() {
        if (!has_joint_states_) {
            RCLCPP_ERROR(this->get_logger(), "无法获取末端位姿：未收到关节状态数据");
            geometry_msgs::msg::PoseStamped empty_pose;
            return empty_pose;
        }
        return move_group_.getCurrentPose();
    }

    // 打印当前末端笛卡尔坐标
    void printCurrentCartesianPosition() {
        if (!has_joint_states_) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "无法打印笛卡尔坐标：未收到关节状态数据");
            return;
        }
        
        try {
            geometry_msgs::msg::PoseStamped current_pose = getCurrentEndEffectorPose();
            
            // 检查位姿是否有效
            if (current_pose.header.stamp.sec == 0 && current_pose.header.stamp.nanosec == 0) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "获取的末端位姿无效");
                return;
            }
            
            // 提取位置和姿态信息
            const auto& position = current_pose.pose.position;
            const auto& orientation = current_pose.pose.orientation;
            
            // 将四元数转换为欧拉角
            tf2::Quaternion q(
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w);
            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);
            
            // 打印笛卡尔坐标信息
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "末端笛卡尔坐标 - 位置: [x: %.6f, y: %.6f, z: %.6f], 姿态: [r: %.6f, p: %.6f, y: %.6f]",
                position.x, position.y, position.z,
                roll, pitch, yaw);
                
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "获取末端笛卡尔坐标失败: %s", e.what());
        }
    }

    // 启动笛卡尔坐标打印线程
    void startCartesianPositionPrinting() {
        if (print_cartesian_running_) {
            return;
        }
        
        print_cartesian_running_ = true;
        print_thread_ = std::thread([this]() {
            rclcpp::Rate rate(10); // 10Hz 打印频率
            
            while (rclcpp::ok() && print_cartesian_running_) {
                this->printCurrentCartesianPosition();
                rate.sleep();
            }
        });
        
        RCLCPP_INFO(this->get_logger(), "笛卡尔坐标实时打印已启动");
    }

    // 停止笛卡尔坐标打印线程
    void stopCartesianPositionPrinting() {
        print_cartesian_running_ = false;
        if (print_thread_.joinable()) {
            print_thread_.join();
        }
        RCLCPP_INFO(this->get_logger(), "笛卡尔坐标实时打印已停止");
    }

    // 启动键盘控制线程（包含r/f按键处理）
    void startKeyboardControl() {
        if (keyboard_running_) {
            return;
        }
        
        keyboard_running_ = true;
        keyboard_thread_ = std::thread([this]() {
            // 设置终端为非阻塞模式
            struct termios oldt, newt;
            tcgetattr(STDIN_FILENO, &oldt);
            newt = oldt;
            newt.c_lflag &= ~(ICANON | ECHO); // 禁用规范模式和回显
            tcsetattr(STDIN_FILENO, TCSANOW, &newt);
            
            RCLCPP_INFO(this->get_logger(), "键盘控制已启动");
            RCLCPP_INFO(this->get_logger(), "使用以下按键控制:");
            RCLCPP_INFO(this->get_logger(), "q: 移动到初始位置  a: 移动到指定位置");
            // RCLCPP_INFO(this->get_logger(), "w: Y+0.1m  s: Y-0.1m");
            // RCLCPP_INFO(this->get_logger(), "e: Z+0.1m  d: Z-0.1m");
            RCLCPP_INFO(this->get_logger(), "z: 运动到黄色木块目标位姿");
            RCLCPP_INFO(this->get_logger(), "r: 夹爪闭合");
            RCLCPP_INFO(this->get_logger(), "f: 夹爪张开");
            RCLCPP_INFO(this->get_logger(), "x: 退出键盘控制");
            
            char c;
            while (rclcpp::ok() && keyboard_running_) {
                // 检查是否有按键输入
                if (read(STDIN_FILENO, &c, 1) > 0) {
                    if (c == 'x') {
                        RCLCPP_INFO(this->get_logger(), "退出键盘控制");
                        break;
                    }
                    // 处理键盘输入（包含r/f按键）
                    handleKeyboardInput(c);
                }
                
                // 短暂休眠避免CPU占用过高
                usleep(10000); // 10ms
            }
            
            // 恢复终端设置
            tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
        });
    }

    // 停止键盘控制线程
    void stopKeyboardControl() {
        keyboard_running_ = false;
        if (keyboard_thread_.joinable()) {
            keyboard_thread_.join();
        }
        RCLCPP_INFO(this->get_logger(), "键盘控制已停止");
    }

    // 运动到木块目标位姿
    void moveToBlockTarget() {
        try {
            geometry_msgs::msg::Pose target_pose = calculateNewPose();
            RCLCPP_INFO(this->get_logger(), "开始规划到木块目标位姿: [x: %.6f, y: %.6f, z: %.6f]",
                        target_pose.position.x, target_pose.position.y, target_pose.position.z);
            planAndSendCartesianTrajectory(target_pose);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "运动到木块目标失败: %s", e.what());
        }
    }

private:
    // 初始化固定变换矩阵
    void initFixedTransform() {
        fixed_transform_ << -5.42524788e-03, -9.97401680e-01, -7.18363041e-02, -5.92093411e+01 / 1000.0,
                           9.99978735e-01, -5.67116663e-03,  3.21980108e-03, -3.67532500e+01 / 1000.0,
                           -3.61883066e-03, -7.18173082e-02,  9.97411238e-01, -6.23418935e+01 / 1000.0,
                           0.00000000e+00,   0.00000000e+00,  0.00000000e+00,  1.00000000e+00;
    }

    // 木块中心点消息回调
    void blockCenterCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        // 过滤无效深度
        if (msg->point.z <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "收到无效木块坐标（z≤0），忽略");
            return;
        }

        latest_block_point_ = msg->point;
        if (!has_block_point_) {
            has_block_point_ = true;
            RCLCPP_INFO(this->get_logger(), "首次收到木块中心点: [x: %.6f, y: %.6f, z: %.6f]",
                        latest_block_point_.x, latest_block_point_.y, latest_block_point_.z);
        } else {
            RCLCPP_DEBUG(this->get_logger(), "木块中心点更新: [x: %.6f, y: %.6f, z: %.6f]",
                        latest_block_point_.x, latest_block_point_.y, latest_block_point_.z);
        }
    }

    // 3D点转换为齐次坐标
    Eigen::Vector4d pointToHomogeneous(const geometry_msgs::msg::Point& point) {
        Eigen::Vector4d homogeneous;
        homogeneous << point.x, point.y, point.z, 1.0;
        return homogeneous;
    }

    // 末端位姿转换为Eigen变换矩阵
    Eigen::Affine3d poseToTransform(const geometry_msgs::msg::Pose& pose) {
        Eigen::Quaterniond quat(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
        Eigen::Affine3d transform(quat);
        transform.translation() << pose.position.x, pose.position.y, pose.position.z;
        return transform;
    }

    // 计算新位姿（木块坐标→固定矩阵变换→末端矩阵融合）
    geometry_msgs::msg::Pose calculateNewPose() {
        // 校验数据有效性
        if (!has_joint_states_) {
            throw std::runtime_error("未收到关节状态数据");
        }
        if (!has_block_point_) {
            throw std::runtime_error("未收到木块中心点数据（请确保检测节点运行）");
        }

        // 获取末端当前位姿
        geometry_msgs::msg::PoseStamped current_ee_pose = getCurrentEndEffectorPose();
        if (current_ee_pose.header.stamp.sec == 0) {
            throw std::runtime_error("末端位姿无效");
        }

        // 木块坐标 → 齐次坐标 → 固定矩阵变换
        Eigen::Vector4d block_homog = pointToHomogeneous(latest_block_point_);
        Eigen::Vector4d block_transformed = fixed_transform_ * block_homog;  // 列向量左乘矩阵
        RCLCPP_INFO(this->get_logger(), "木块坐标经固定矩阵变换后: [x: %.6f, y: %.6f, z: %.6f]",
                    block_transformed.x(), block_transformed.y(), block_transformed.z());

        // 末端位姿 → 变换矩阵（T_基→末端）
        Eigen::Affine3d T_ee = poseToTransform(current_ee_pose.pose);

        // 融合计算：新坐标 = T_基→末端 * 变换后木块坐标
        Eigen::Vector4d new_point_homog = T_ee * block_transformed;

        // 构造新位姿（位置用计算结果，姿态沿用末端当前姿态）
        geometry_msgs::msg::Pose new_pose = current_ee_pose.pose;
        new_pose.position.x = new_point_homog.x();
        new_pose.position.y = new_point_homog.y();
        new_pose.position.z = new_point_homog.z();

        return new_pose;
    }

    // 处理键盘输入
    void handleKeyboardInput(char key) {
        if (!has_joint_states_) {
            RCLCPP_ERROR(this->get_logger(), "无法处理键盘输入：未收到关节状态数据");
            return;
        }
        
        try {
            if (key == 'r') {
                std_msgs::msg::UInt8 msg; 
                msg.data = 0b00000000;
                float_input_pub_->publish(msg);
                RCLCPP_INFO(this->get_logger(), "已发布0到/float_input话题");
                return;
            } 
            else if (key == 'f') {
                std_msgs::msg::UInt8 msg; 
                msg.data = 0b00000001;
                float_input_pub_->publish(msg);
                RCLCPP_INFO(this->get_logger(), "已发布1到/float_input话题");
                return;
            }
            else if (key == 't') {
                std_msgs::msg::UInt8 msg; 
                msg.data = 0b00000000;
                msc_io_input_pub_->publish(msg);
                RCLCPP_INFO(this->get_logger(), "已发布0到/msc_io_input话题");
                return;
            }
            else if (key == 'g') {
                std_msgs::msg::UInt8 msg; 
                msg.data = 0b00000001;
                msc_io_input_pub_->publish(msg);
                RCLCPP_INFO(this->get_logger(), "已发布1到/msc_io_input话题");
                return;
            }

            // 机械臂控制按键处理
            geometry_msgs::msg::PoseStamped current_pose = getCurrentEndEffectorPose();
            if (current_pose.header.stamp.sec == 0) {
                RCLCPP_ERROR(this->get_logger(), "无法获取有效末端位姿");
                return;
            }
            
            geometry_msgs::msg::Pose target_pose = current_pose.pose;
            tf2::Quaternion q;

            // 根据按键调整目标位姿
            switch (key) {
                case 'q': 
                    target_pose.position.x = -0.078015;    // X坐标(米)
                    target_pose.position.y = 0.562102;    // Y坐标(米)
                    target_pose.position.z = 0.311458;    // Z坐标(米)
                    q.setRPY(3.127023, -0.772784, 1.511413);  // 欧拉角(弧度)
                    target_pose.orientation = tf2::toMsg(q);
                    RCLCPP_INFO(this->get_logger(), "移到指定位置1");
                    break;
                case 'a': 
                    target_pose.position.x = 0.117547;    // X坐标(米)
                    target_pose.position.y = 0.671869;    // Y坐标(米)
                    target_pose.position.z = -0.109907;    // Z坐标(米)
                    q.setRPY(3.111912, -0.794568, 1.470756);  // 欧拉角(弧度)
                    target_pose.orientation = tf2::toMsg(q);
                    RCLCPP_INFO(this->get_logger(), "移到指定位置2");
                    break;
                // case 'w': // Y轴增加0.1米
                //     target_pose.position.y += 0.1;
                //     RCLCPP_INFO(this->get_logger(), "Y轴增加0.1米");
                //     break;
                // case 's': // Y轴减少0.1米
                //     target_pose.position.y -= 0.1;
                //     RCLCPP_INFO(this->get_logger(), "Y轴减少0.1米");
                //     break;
                // case 'e': // Z轴增加0.1米
                //     target_pose.position.z += 0.1;
                //     RCLCPP_INFO(this->get_logger(), "Z轴增加0.1米");
                //     break;
                // case 'd': // Z轴减少0.1米
                //     target_pose.position.z -= 0.1;
                //     RCLCPP_INFO(this->get_logger(), "Z轴减少0.1米");
                //     break;
                case 'z': // 运动到木块目标位姿
                    moveToBlockTarget();
                    return; 
                default:
                    return;
            }
            
            // 规划并执行轨迹
            planAndSendCartesianTrajectory(target_pose);
            
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "处理键盘输入时出错: %s", e.what());
        }
    }

    // 使用路径点进行笛卡尔路径规划
    void planCartesianPath(const geometry_msgs::msg::Pose& target_pose)
    {
        if (!has_joint_states_) {
            RCLCPP_ERROR(this->get_logger(), "无法规划路径：未收到关节状态数据");
            return;
        }

        // 获取当前末端执行器位姿
        geometry_msgs::msg::PoseStamped current_pose = move_group_.getCurrentPose();
        if (current_pose.header.stamp.sec == 0) {
            RCLCPP_ERROR(this->get_logger(), "无法获取有效末端位姿");
            return;
        }
        
        // 创建路径点向量
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(current_pose.pose);  // 起点:当前位置
        waypoints.push_back(target_pose);       // 终点:目标位置

        // 设置运动参数(降低速度提高成功率)
        move_group_.setMaxVelocityScalingFactor(0.1);
        move_group_.setMaxAccelerationScalingFactor(0.1);

        // 计算笛卡尔路径
        moveit_msgs::msg::RobotTrajectory trajectory;
        double fraction = move_group_.computeCartesianPath(
            waypoints, 
            0.005,  // 步长(米)
            0.0,   // 跳跃阈值(禁用)
            trajectory);

        if (fraction >= 0.9) {  // 至少90%的路径被成功计算
            RCLCPP_INFO(this->get_logger(), "计算笛卡尔路径成功(完成度%.2f%%)", fraction * 100.0);
            
            // 转换为规划结果
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            plan.trajectory_ = trajectory;
            
            // 将轨迹写入文件
            writeTrajectoryToFile(plan.trajectory_, "cartesian_waypoints_trajectory.txt");
            
            // 发送轨迹到动作服务器
            sendTrajectoryToActionServer(plan.trajectory_);
        } else {
            RCLCPP_ERROR(this->get_logger(), "计算笛卡尔路径失败(仅完成%.2f%%)", fraction * 100.0);
        }
    }

    // 关节状态回调函数
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // 更新当前关节位置
        current_joint_positions_.assign(msg->position.begin(), msg->position.end());
        
        // 标记已收到关节状态数据
        if (!has_joint_states_) {
            has_joint_states_ = true;
            RCLCPP_INFO(this->get_logger(), "首次接收到关节状态数据");
        }
        
        // 打印当前关节角度(调试用)
        RCLCPP_INFO(this->get_logger(), "当前关节角度: [%f, %f, %f, %f, %f, %f]",
                   current_joint_positions_[0], current_joint_positions_[1], current_joint_positions_[2],
                   current_joint_positions_[3], current_joint_positions_[4], current_joint_positions_[5]);
    }

    // 发送轨迹到动作服务器
    void sendTrajectoryToActionServer(const moveit_msgs::msg::RobotTrajectory& trajectory)
    {
        // 等待动作服务器
        if (!action_client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "动作服务器不可用");
            return;
        }

        // 设置目标消息
        auto goal_msg = ExecuteTrajectory::Goal();
        goal_msg.trajectory = trajectory;

        // 设置动作目标选项
        auto send_goal_options = rclcpp_action::Client<ExecuteTrajectory>::SendGoalOptions();
        
        // 目标响应回调
        send_goal_options.goal_response_callback =
            [this](const GoalHandleExecuteTrajectory::SharedPtr & goal_handle) {
                if (!goal_handle) {
                    RCLCPP_ERROR(this->get_logger(), "目标被拒绝");
                } else {
                    RCLCPP_INFO(this->get_logger(), "目标被接受");
                }
            };

        // 结果回调
        send_goal_options.result_callback =
            [this](const GoalHandleExecuteTrajectory::WrappedResult & result) {
                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        RCLCPP_INFO(this->get_logger(), "执行成功");
                        break;
                    case rclcpp_action::ResultCode::ABORTED:
                        RCLCPP_ERROR(this->get_logger(), "执行中止");
                        break;
                    case rclcpp_action::ResultCode::CANCELED:
                        RCLCPP_ERROR(this->get_logger(), "执行取消");
                        break;
                    default:
                        RCLCPP_ERROR(this->get_logger(), "未知结果");
                        break;
                }
            };

        // 异步发送目标
        action_client_->async_send_goal(goal_msg, send_goal_options);
    }

    // 将轨迹写入文件
    void writeTrajectoryToFile(const moveit_msgs::msg::RobotTrajectory& trajectory, const std::string& filename)
    {
        // 打开文件
        std::ofstream outfile(filename);
        if (!outfile.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开文件: %s", filename.c_str());
            return;
        }

        // 写入文件头信息
        auto now = std::chrono::system_clock::now();
        auto now_time = std::chrono::system_clock::to_time_t(now);
        outfile << "# 笛卡尔空间轨迹数据 - 生成时间: " << std::ctime(&now_time);
        outfile << "# 关节名称: ";
        for (const auto& name : joint_names_) {
            outfile << name << " ";
        }
        outfile << "\n# 格式: 起始时间(秒) 关节1 关节2 关节3 关节4 关节5 关节6\n";

        // 写入每个轨迹点
        const auto& points = trajectory.joint_trajectory.points;
        for (const auto& point : points) {
            // 写入时间戳
            outfile << std::fixed << std::setprecision(6) 
                   << point.time_from_start.sec + point.time_from_start.nanosec * 1e-9 << " ";
            
            // 写入关节角度
            for (const auto& pos : point.positions) {
                outfile << std::setprecision(6) << pos << " ";
            }
            outfile << "\n";
        }

        // 关闭文件
        outfile.close();
        RCLCPP_INFO(this->get_logger(), "轨迹已成功写入文件: %s", filename.c_str());
    }

    // 成员变量
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;  // TF缓冲区
    tf2_ros::TransformListener tf_listener_;      // TF监听器
    moveit::planning_interface::MoveGroupInterface move_group_;  // MoveIt运动组接口
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;  // 关节状态订阅器
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr block_center_sub_;  // 木块坐标订阅器
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr float_input_pub_;  // /float_input发布者
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr msc_io_input_pub_;  // /float_input发布者
    rclcpp_action::Client<ExecuteTrajectory>::SharedPtr action_client_;  // 动作客户端
    std::vector<double> current_joint_positions_;  // 当前关节位置
    std::vector<std::string> joint_names_;         // 关节名称
    std::thread print_thread_;                     // 打印线程
    std::atomic<bool> print_cartesian_running_;    // 打印线程运行标志
    std::thread keyboard_thread_;                  // 键盘控制线程
    std::atomic<bool> keyboard_running_;           // 键盘控制线程运行标志
    std::atomic<bool> has_joint_states_;           // 是否收到关节状态数据
    std::atomic<bool> has_block_point_;            // 是否收到木块中心点
    geometry_msgs::msg::Point latest_block_point_; // 最新木块3D坐标
    Eigen::Matrix4d fixed_transform_;              // 固定变换矩阵（4x4）
};

int main(int argc, char**argv)
{
    // 初始化ROS2
    rclcpp::init(argc, argv);
    auto planner = std::make_shared<CartesianTrajectoryPlanner>();
    
    // 保持节点运行
    rclcpp::spin(planner);
    rclcpp::shutdown();
    return 0;
}

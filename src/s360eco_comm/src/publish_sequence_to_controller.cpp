/************* 功能：实现数据发送部分 *******************/
/********************* 订阅/float_input话题并转发11004端口 *********************/

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstring>
#include <unistd.h>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include <condition_variable>
#include <iostream>
#include <thread>
#include "sensor_msgs/msg/joint_state.hpp"
#include <std_msgs/msg/u_int8.hpp>
#include <limits>                
#include <bitset> 

#define RECVMAXBUF 16384
#define POSITION_TOLERANCE 0.01  // 位置容差
#define TIMEOUT_SEC 10.0         // 执行超时时间

using namespace std;
using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
using GoalHandleExecuteTrajectory = rclcpp_action::ServerGoalHandle<ExecuteTrajectory>;

// 定义用于存储Motion消息的结构体
struct ROS_msg_header {
    int msg_length;
    int msg_type;
    int comm_type;
    int reply_code;
};

struct robjoint {
    float rax_1;
    float rax_2;
    float rax_3;
    float rax_4;
    float rax_5;
    float rax_6;
};

struct extjoint {
    float eax_a;
    float eax_b;
    float eax_c;
    float eax_d;
};

struct msg_joint_data {
    struct ROS_msg_header header;
    int robot_id;
    int sequence_id;
    int valid_fields;
    float time;
    struct robjoint joints;
    struct extjoint ext_axes;
    struct robjoint rob_vel;
    struct extjoint ext_vel;
    struct robjoint rob_acc;
    struct extjoint ext_acc;
};

class MotionActionServer : public rclcpp::Node {
public:
    explicit MotionActionServer() 
        : Node("motion_action_server"){
        
        // 1. 初始化Socket（连接11000端口）
        socket_fd1 = socket(AF_INET, SOCK_STREAM, 0);
        if (socket_fd1 == -1) {
            RCLCPP_ERROR(this->get_logger(), "Socket creation failed");
            return;
        }

        struct sockaddr_in server_addr1;
        server_addr1.sin_family = AF_INET;
        server_addr1.sin_port = htons(11000);
        inet_pton(AF_INET, "192.168.10.10", &server_addr1.sin_addr);

        if (connect(socket_fd1, (struct sockaddr*)&server_addr1, sizeof(server_addr1)) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Socket connection to 11000 failed");
            close(socket_fd1);
            return;
        }

        // 2. 创建Action Server（处理轨迹执行请求）
        this->action_server_ = rclcpp_action::create_server<ExecuteTrajectory>(
            this,
            "/execute_trajectory",
            std::bind(&MotionActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&MotionActionServer::handle_cancel, this, std::placeholders::_1),
            std::bind(&MotionActionServer::handle_accepted, this, std::placeholders::_1));

        // 3. 订阅关节状态话题
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states",
            rclcpp::SensorDataQoS(),
            std::bind(&MotionActionServer::joint_state_callback, this, std::placeholders::_1));

        // 4. 创建/float_input话题订阅器
        float_input_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
            "/float_input",
            10,  
            std::bind(&MotionActionServer::float_input_callback, this, std::placeholders::_1));

        // 5. 创建/msc_io_input话题订阅器
        msc_io_input_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
            "/msc_io_input",
            10,  
            std::bind(&MotionActionServer::msc_io_input_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Motion Action Server initialized:");
        RCLCPP_INFO(this->get_logger(), "- Connected to 11000 port");
        RCLCPP_INFO(this->get_logger(), "- Subscribed to /joint_states");
        RCLCPP_INFO(this->get_logger(), "- Subscribed to /float_input (forward to 11004 port)");
        RCLCPP_INFO(this->get_logger(), "- Subscribed to /msc_io_input (forward to 110045 port)");
    }

    ~MotionActionServer() {
        // 清理Socket资源
        if (socket_fd1 != -1) {
            close(socket_fd1);
            RCLCPP_INFO(this->get_logger(), "11000 port socket closed");
        }
    }

private:
    // 成员变量清理
    int socket_fd1 = -1;
    rclcpp_action::Server<ExecuteTrajectory>::SharedPtr action_server_;
    std::mutex mutex_;
    std::vector<double> current_positions_;
    std::vector<double> target_positions_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    // /float_input话题订阅器
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr float_input_sub_;
    // /msc_io_input话题订阅器
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr msc_io_input_sub_;

    // /float_input话题回调函数：接收数据并转发到11004端口
    void float_input_callback(const std_msgs::msg::UInt8::SharedPtr msg) {
        uint8_t input_value = msg->data;
        RCLCPP_INFO(this->get_logger(), "Received UInt8 data from /float_input: %d", input_value);
        
        // 调用发送函数，将数据转发到11004端口
        sendTo11004(input_value);
    }

    //发送uint8_t数据到11004端口（TCP连接，单次发送后关闭）
    void sendTo11004(uint8_t value) {  
        // 临时创建Socket
        int sockfd = socket(AF_INET, SOCK_STREAM, 0);
        if (sockfd == -1) {
            RCLCPP_ERROR(this->get_logger(), "Create socket for 11004 failed");
            return;
        }

        // 配置11004端口地址
        struct sockaddr_in serv_addr;
        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port = htons(11004);
        inet_pton(AF_INET, "192.168.10.10", &serv_addr.sin_addr);

        // 连接11004端口
        if (connect(sockfd, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Connect to 11004 port failed");
            close(sockfd);
            return;
        }

        // 发送uint8_t数据
        ssize_t send_len = write(sockfd, &value, sizeof(uint8_t));  // 改为uint8_t的大小（1字节）
        if (send_len == -1) {
            RCLCPP_ERROR(this->get_logger(), "Send data to 11004 failed");
        } else if (send_len != sizeof(uint8_t)) {
            RCLCPP_WARN(this->get_logger(), "Incomplete data sent to 11004 (sent %zd/%zu bytes)", 
                        send_len, sizeof(uint8_t));
        } else {
            RCLCPP_INFO(this->get_logger(), "Successfully sent 0b%s to 11004 port", 
            std::bitset<8>(value).to_string().c_str());
        }

        // 关闭临时Socket
        close(sockfd);
    }

    // /msc_io_input话题回调函数：接收数据并转发到11005端口
    void msc_io_input_callback(const std_msgs::msg::UInt8::SharedPtr msg) {
        uint8_t input_value = msg->data;
        RCLCPP_INFO(this->get_logger(), "Received UInt8 data from /msc_io_input: %d", input_value);
        
        // 调用发送函数，将数据转发到11004端口
        sendTo11005(input_value);
    }

    //发送uint8_t数据到11005端口（TCP连接，单次发送后关闭）
    void sendTo11005(uint8_t value) {  
        // 临时创建Socket
        int sockfd = socket(AF_INET, SOCK_STREAM, 0);
        if (sockfd == -1) {
            RCLCPP_ERROR(this->get_logger(), "Create socket for 11005 failed");
            return;
        }

        // 配置11005端口地址
        struct sockaddr_in serv_addr;
        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port = htons(11005);
        inet_pton(AF_INET, "192.168.10.10", &serv_addr.sin_addr);

        // 连接11004端口
        if (connect(sockfd, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Connect to 11005 port failed");
            close(sockfd);
            return;
        }

        // 发送uint8_t数据
        ssize_t send_len = write(sockfd, &value, sizeof(uint8_t));  // 改为uint8_t的大小（1字节）
        if (send_len == -1) {
            RCLCPP_ERROR(this->get_logger(), "Send data to 11005 failed");
        } else if (send_len != sizeof(uint8_t)) {
            RCLCPP_WARN(this->get_logger(), "Incomplete data sent to 11005 (sent %zd/%zu bytes)", 
                        send_len, sizeof(uint8_t));
        } else {
            RCLCPP_INFO(this->get_logger(), "Successfully sent 0b%s to 11005 port", 
            std::bitset<8>(value).to_string().c_str());
        }

        // 关闭临时Socket
        close(sockfd);
    }


    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const ExecuteTrajectory::Goal> goal) {
        RCLCPP_INFO(this->get_logger(), "Received trajectory execution request");
        (void)uuid; 
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleExecuteTrajectory> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel trajectory");
        (void)goal_handle; 
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandleExecuteTrajectory> goal_handle) {
        // 启动独立线程执行轨迹，避免阻塞主线程
        std::thread{std::bind(&MotionActionServer::execute, this, std::placeholders::_1), goal_handle}.detach();
    }

    // 关节状态回调
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        current_positions_ = msg->position;
    }

    // 位置到达检查
    bool check_position_reached() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (current_positions_.empty() || target_positions_.empty() || 
            current_positions_.size() != target_positions_.size()) {
            return false;
        }

        // 逐个关节检查位置容差
        for (size_t i = 0; i < current_positions_.size(); ++i) {
            if (fabs(current_positions_[i] - target_positions_[i]) > POSITION_TOLERANCE) {
                return false;
            }
        }
        return true;
    }

    // 轨迹执行逻辑
    void execute(const std::shared_ptr<GoalHandleExecuteTrajectory> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Starting trajectory execution...");
        
        const auto goal = goal_handle->get_goal();
        auto result = std::make_shared<ExecuteTrajectory::Result>();
        auto feedback = std::make_shared<ExecuteTrajectory::Feedback>();

        // 1. 处理轨迹数据
        if (!process_trajectory(goal->trajectory)) {
            result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
            goal_handle->abort(result);
            RCLCPP_ERROR(this->get_logger(), "Trajectory processing failed");
            return;
        }

        // 2. 设置目标位置
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto& last_point = goal->trajectory.joint_trajectory.points.back();
            target_positions_ = last_point.positions;
        }

        // 3. 执行监控循环
        auto start_time = this->now();
        rclcpp::Rate loop_rate(10);  // 10Hz检查频率
        bool execution_success = false;
        
        while (rclcpp::ok()) {
            // 检查超时
            if ((this->now() - start_time).seconds() > TIMEOUT_SEC) {
                RCLCPP_WARN(this->get_logger(), "Execution timeout (%.1f sec reached)", TIMEOUT_SEC);
                break;
            }

            // 检查是否到达目标位置
            if (check_position_reached()) {
                execution_success = true;
                RCLCPP_INFO(this->get_logger(), "Target position reached (tolerance: %.2f)", POSITION_TOLERANCE);
                break;
            }

            loop_rate.sleep();
        }

        // 4. 返回执行结果
        if (execution_success) {
            result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
            goal_handle->succeed(result);
        } else {
            result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT;
            goal_handle->abort(result);
        }
    }

    // 轨迹数据处理
    bool process_trajectory(const moveit_msgs::msg::RobotTrajectory & trajectory) {
        int point_count = trajectory.joint_trajectory.points.size();
        if (point_count == 0) {
            RCLCPP_WARN(this->get_logger(), "Received empty trajectory");
            return false;
        }

        // 动态分配轨迹点内存（处理完成后释放）
        msg_joint_data *motion_msg_array = new msg_joint_data[point_count];
        int sequence_id = -1;  // 轨迹点序号
        
        for (int i = 0; i < point_count; ++i) {
            const auto& point = trajectory.joint_trajectory.points[i];
            
            // 处理序号：最后一个点设为-3，其余递增
            if (i == point_count - 1) {
                sequence_id = -3;
            } else if (sequence_id == 0) {
                sequence_id = 1;
            }
            
            // 时间转换：从ros::Duration转换为毫秒（float类型）
            float time_ms = static_cast<float>(point.time_from_start.sec * 1000.0 + 
                                              point.time_from_start.nanosec / 1000000.0);
            
            // 填充消息头（固定格式，原逻辑保留）
            motion_msg_array[i].header.msg_length = 148;  // 固定长度（需与ECI控制器匹配）
            motion_msg_array[i].header.msg_type = 14;
            motion_msg_array[i].header.comm_type = 1;
            motion_msg_array[i].header.reply_code = 0;
            motion_msg_array[i].robot_id = 0;
            motion_msg_array[i].sequence_id = sequence_id;
            motion_msg_array[i].valid_fields = 0;
            motion_msg_array[i].time = time_ms;
            
            // 填充机器人关节位置（取轨迹点的位置数据）
            motion_msg_array[i].joints.rax_1 = static_cast<float>(point.positions[0]);
            motion_msg_array[i].joints.rax_2 = static_cast<float>(point.positions[1]);
            motion_msg_array[i].joints.rax_3 = static_cast<float>(point.positions[2]);
            motion_msg_array[i].joints.rax_4 = static_cast<float>(point.positions[3]);
            motion_msg_array[i].joints.rax_5 = static_cast<float>(point.positions[4]);
            motion_msg_array[i].joints.rax_6 = static_cast<float>(point.positions[5]);
            
            // 外部轴位置：默认填充0（原逻辑保留）
            memset(&motion_msg_array[i].ext_axes, 0, sizeof(extjoint));
            
            // 机器人关节速度：若轨迹有速度数据则填充，否则填0
            if (!point.velocities.empty()) {
                motion_msg_array[i].rob_vel.rax_1 = static_cast<float>(point.velocities[0]);
                motion_msg_array[i].rob_vel.rax_2 = static_cast<float>(point.velocities[1]);
                motion_msg_array[i].rob_vel.rax_3 = static_cast<float>(point.velocities[2]);
                motion_msg_array[i].rob_vel.rax_4 = static_cast<float>(point.velocities[3]);
                motion_msg_array[i].rob_vel.rax_5 = static_cast<float>(point.velocities[4]);
                motion_msg_array[i].rob_vel.rax_6 = static_cast<float>(point.velocities[5]);
            } else {
                memset(&motion_msg_array[i].rob_vel, 0, sizeof(robjoint));
            }
            
            // 外部轴速度：默认填充0
            memset(&motion_msg_array[i].ext_vel, 0, sizeof(extjoint));
            
            // 机器人关节加速度：若轨迹有加速度数据则填充，否则填0
            if (!point.accelerations.empty()) {
                motion_msg_array[i].rob_acc.rax_1 = static_cast<float>(point.accelerations[0]);
                motion_msg_array[i].rob_acc.rax_2 = static_cast<float>(point.accelerations[1]);
                motion_msg_array[i].rob_acc.rax_3 = static_cast<float>(point.accelerations[2]);
                motion_msg_array[i].rob_acc.rax_4 = static_cast<float>(point.accelerations[3]);
                motion_msg_array[i].rob_acc.rax_5 = static_cast<float>(point.accelerations[4]);
                motion_msg_array[i].rob_acc.rax_6 = static_cast<float>(point.accelerations[5]);
            } else {
                memset(&motion_msg_array[i].rob_acc, 0, sizeof(robjoint));
            }
            
            // 外部轴加速度：默认填充0
            memset(&motion_msg_array[i].ext_acc, 0, sizeof(extjoint));
            
            sequence_id++;
        }

        
        // 向11000端口发送轨迹数据
        for (int i = 0; i < point_count; ++i) {
            char buffer[sizeof(msg_joint_data)] = {};
            memcpy(buffer, &motion_msg_array[i], sizeof(msg_joint_data));
            if (send(socket_fd1, buffer, sizeof(buffer), 0) == -1) {
                RCLCPP_ERROR(this->get_logger(), "Failed to send trajectory point %d", i);
                delete[] motion_msg_array;
                return false;
            }
        }
        
        // 释放动态内存
        delete[] motion_msg_array;
        return true;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotionActionServer>();
    rclcpp::spin(node);  
    rclcpp::shutdown();
    return 0;
}

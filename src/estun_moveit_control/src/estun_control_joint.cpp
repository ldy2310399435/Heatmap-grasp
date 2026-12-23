/************* 功能：实现关节点到点控制部分 *******************/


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
#include <fstream>  // 添加文件流支持
#include <iomanip>  // 用于控制输出格式
#include <chrono>   // 用于时间戳

using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
using GoalHandleExecuteTrajectory = rclcpp_action::ClientGoalHandle<ExecuteTrajectory>;

class JointTrajectoryPlanner : public rclcpp::Node
{
public:
    JointTrajectoryPlanner() 
    : Node("joint_trajectory_planner"),
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
      tf_listener_(*tf_buffer_),
      move_group_(
          std::shared_ptr<rclcpp::Node>(std::move(this)), 
          "manipulator",
          tf_buffer_)
    {
        // 初始化关节状态订阅器
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                this->jointStateCallback(msg);
            });

        // 初始化动作客户端
        action_client_ = rclcpp_action::create_client<ExecuteTrajectory>(
            this, "/execute_trajectory");

        // 设置MoveGroup参数
        move_group_.setPlanningTime(5.0);
        move_group_.setNumPlanningAttempts(10);
        move_group_.setMaxVelocityScalingFactor(0.5);
        move_group_.setMaxAccelerationScalingFactor(0.5);

        // 关节名称顺序
        joint_names_ = {"Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"};

        RCLCPP_INFO(this->get_logger(), "Joint Trajectory Planner initialized");
    }

    // 规划并发送轨迹
    void planAndSendTrajectory(const std::vector<double>& target_joints)
    {
        if (target_joints.size() != joint_names_.size()) {
            RCLCPP_ERROR(this->get_logger(), "Target joint count doesn't match expected joint count");
            return;
        }

        // 设置目标关节状态
        move_group_.setJointValueTarget(target_joints);

        // 规划轨迹
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            RCLCPP_INFO(this->get_logger(), "Planning succeeded");
            
            // 将轨迹写入文件
            writeTrajectoryToFile(plan.trajectory_, "trajectory.txt");
            
            // 发送轨迹到动作服务器
            sendTrajectoryToActionServer(plan.trajectory_);
        } else {
            RCLCPP_ERROR(this->get_logger(), "Planning failed");
        }
    }

private:
    // 关节状态回调
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        current_joint_positions_.assign(msg->position.begin(), msg->position.end());
        
        RCLCPP_INFO(this->get_logger(), "Current joints: [%f, %f, %f, %f, %f, %f]",
                   current_joint_positions_[0], current_joint_positions_[1], current_joint_positions_[2],
                   current_joint_positions_[3], current_joint_positions_[4], current_joint_positions_[5]);
    }

    // 发送轨迹到动作服务器
    void sendTrajectoryToActionServer(const moveit_msgs::msg::RobotTrajectory& trajectory)
    {
        if (!action_client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available");
            return;
        }

        auto goal_msg = ExecuteTrajectory::Goal();
        goal_msg.trajectory = trajectory;

        auto send_goal_options = rclcpp_action::Client<ExecuteTrajectory>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            [this](const GoalHandleExecuteTrajectory::SharedPtr & goal_handle) {
                if (!goal_handle) {
                    RCLCPP_ERROR(this->get_logger(), "Goal rejected");
                } else {
                    RCLCPP_INFO(this->get_logger(), "Goal accepted");
                }
            };

        send_goal_options.result_callback =
            [this](const GoalHandleExecuteTrajectory::WrappedResult & result) {
                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        RCLCPP_INFO(this->get_logger(), "Execution succeeded");
                        break;
                    case rclcpp_action::ResultCode::ABORTED:
                        RCLCPP_ERROR(this->get_logger(), "Execution aborted");
                        break;
                    case rclcpp_action::ResultCode::CANCELED:
                        RCLCPP_ERROR(this->get_logger(), "Execution canceled");
                        break;
                    default:
                        RCLCPP_ERROR(this->get_logger(), "Unknown result");
                        break;
                }
            };

        action_client_->async_send_goal(goal_msg, send_goal_options);
    }

    // 将轨迹写入文件
    void writeTrajectoryToFile(const moveit_msgs::msg::RobotTrajectory& trajectory, const std::string& filename)
    {
        std::ofstream outfile(filename);
        if (!outfile.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open file for writing: %s", filename.c_str());
            return;
        }

        // 写入文件头
        auto now = std::chrono::system_clock::now();
        auto now_time = std::chrono::system_clock::to_time_t(now);
        outfile << "# Trajectory data - Generated at: " << std::ctime(&now_time);
        outfile << "# Joint names: ";
        for (const auto& name : joint_names_) {
            outfile << name << " ";
        }
        outfile << "\n# Format: time_from_start(sec) joint1 joint2 joint3 joint4 joint5 joint6\n";

        // 写入每个轨迹点
        const auto& points = trajectory.joint_trajectory.points;
        for (const auto& point : points) {
            // 写入时间
            outfile << std::fixed << std::setprecision(6) 
                   << point.time_from_start.sec + point.time_from_start.nanosec * 1e-9 << " ";
            
            // 写入关节位置
            for (const auto& pos : point.positions) {
                outfile << std::setprecision(6) << pos << " ";
            }
            outfile << "\n";
        }

        outfile.close();
        RCLCPP_INFO(this->get_logger(), "Trajectory successfully written to %s", filename.c_str());
    }

    // 成员变量
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    moveit::planning_interface::MoveGroupInterface move_group_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp_action::Client<ExecuteTrajectory>::SharedPtr action_client_;
    std::vector<double> current_joint_positions_;
    std::vector<std::string> joint_names_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto planner = std::make_shared<JointTrajectoryPlanner>();
    
    // 示例目标关节角度
    std::vector<double> target_joints = {3.14, 0.0, 0.0, 0.0, 0.0, 0.0};
    
    // 设置循环频率
 
        // 在这里可以设置不同的目标关节角度
        planner->planAndSendTrajectory(target_joints);
        rclcpp::spin_some(planner);

    
    
    rclcpp::shutdown();
    return 0;
}

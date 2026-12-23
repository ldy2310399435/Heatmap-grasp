/************* 功能：实现数据接收部分 *******************/



#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstring>
#include <vector>
#include <thread>
#include <chrono>
#define RECVMAXBUF 16384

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

struct ROS_msg_header {
    int msg_length;
    int msg_type;
    int comm_type;
    int reply_code;
};

struct ROS_msg_joint_data
{
	struct ROS_msg_header header;
	int sequence_id;
	struct robjoint joints;
	struct extjoint ext_axes;
};


class RobotStatusSubscriber : public rclcpp::Node
{
public:
    RobotStatusSubscriber() : Node("robot_status_subscriber")
    {
        joint_state_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 100);

        // 创建 Socket 1
        socket_fd_1_ = socket(AF_INET, SOCK_STREAM, 0);
        if (socket_fd_1_ == -1) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create socket for robot controller 1");
            return;
        }
	    int opt = 1;
	    setsockopt(socket_fd_1_,SOL_SOCKET,SO_REUSEADDR,&opt,sizeof( opt ));
        // 创建 Socket 2
        // socket_fd_2_ = socket(AF_INET, SOCK_STREAM, 0);
        // if (socket_fd_2_ == -1) {
        //     RCLCPP_ERROR(this->get_logger(), "Failed to create socket for robot controller 2");
        //     close(socket_fd_1_);
        //     return;
        // }
	    // setsockopt(socket_fd_2_,SOL_SOCKET,SO_REUSEADDR,&opt,sizeof( opt ));
        // 连接到机器人控制器1
        struct sockaddr_in server_addr_1;
        server_addr_1.sin_family = AF_INET;
        server_addr_1.sin_port = htons(server_port_1_); // 假设机器人控制器1端口号为 server_port_1_
        inet_pton(AF_INET, server_ip_1_.c_str(), &server_addr_1.sin_addr); // 假设机器人控制器1 IP 地址为 server_ip_1_

        int res = connect(socket_fd_1_, (struct sockaddr*)&server_addr_1, sizeof(server_addr_1));
        if (res == -1) {
            RCLCPP_ERROR(this->get_logger(), "Failed to connect to robot controller 1");
            close(socket_fd_1_);
            //close(socket_fd_2_);
            return;
        }
        RCLCPP_INFO(this->get_logger(), "port bind success robot controller 1");
        // 连接到机器人控制器2
        // struct sockaddr_in server_addr_2;
        // server_addr_2.sin_family = AF_INET;
        // server_addr_2.sin_port = htons(server_port_2_); // 假设机器人控制器2端口号为 server_port_2_
        // inet_pton(AF_INET, server_ip_2_.c_str(), &server_addr_2.sin_addr); // 假设机器人控制器2 IP 地址为 server_ip_2_

        // res = connect(socket_fd_2_, (struct sockaddr*)&server_addr_2, sizeof(server_addr_2));
        // if (res == -1) {
        //     RCLCPP_ERROR(this->get_logger(), "Failed to connect to robot controller 2");
        //     close(socket_fd_1_);
        //     close(socket_fd_2_);
        //     return;
        // }
        // RCLCPP_INFO(this->get_logger(), "port bind success robot controller 2");
        // // 连接到机器人控制器2
        // 创建接收机器人状态信息的线程
        recv_thread_1_ = std::thread([this]() { this->receiveRobotStatus(socket_fd_1_,1); });
        //recv_thread_2_ = std::thread([this]() { this->receiveRobotStatus(socket_fd_2_, 2); });
    }

    ~RobotStatusSubscriber()
    {
        close(socket_fd_1_);
      //  close(socket_fd_2_);
        recv_thread_1_.join();
        //recv_thread_2_.join();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
    int socket_fd_1_;
    // int socket_fd_2_;
    std::string server_ip_1_ = "192.168.10.10"; // 假设机器人控制器1 IP 地址
    int server_port_1_ = 11002; // 假设机器人控制器1端口号
    // std::string server_ip_2_ = "127.0.0.1"; // 假设机器人控制器2 IP 地址
    // int server_port_2_ = 12002; // 假设机器人控制器2端口号
    std::thread recv_thread_1_;
    //std::thread recv_thread_2_;
    int i=0;
    void receiveRobotStatus(int socket_fd1,int robot_id)
    {
        char buffer1[RECVMAXBUF] = {};
        //char buffer2[RECVMAXBUF] = {};
        while (rclcpp::ok()) {
            ++i;
            ssize_t bytes_received1 = recv(socket_fd1, buffer1, sizeof(buffer1), 0);
            if (bytes_received1 == -1) {
                RCLCPP_ERROR(this->get_logger(), "Failed to receive data from robot controller %d", robot_id);
                return;
            } else if (bytes_received1 == 0) {
                RCLCPP_INFO(this->get_logger(), "Connection closed by robot controller %d", robot_id);
                return;
            }
            ROS_msg_joint_data* received_data1 = reinterpret_cast<ROS_msg_joint_data*>(buffer1);

            // ssize_t bytes_received2 = recv(socket_fd2, buffer2, sizeof(buffer2), 0);
            // if (bytes_received2 == -1) {
            //     RCLCPP_ERROR(this->get_logger(), "Failed to receive data from robot controller %d", robot_id);
            //     return;
            // } else if (bytes_received2 == 0) {
            //     RCLCPP_INFO(this->get_logger(), "Connection closed by robot controller %d", robot_id);
            //     return;
            // }
            // ROS_msg_joint_data* received_data2 = reinterpret_cast<ROS_msg_joint_data*>(buffer2);

            // 解析机器人状态信息并发布到 /joint_states 话题
            sensor_msgs::msg::JointState joint_state;
            joint_state.header.frame_id="world";
            joint_state.header.stamp = this->now();
            /*
            if(i>=100)
            {
                joint_state.header.stamp.sec+=1;
                joint_state.header.stamp.nanosec=0;
                i-=100;
            }
            else
            joint_state.header.stamp.nanosec+=i*10000000;
*/
            joint_state.name = {"Joint2","Joint3","Joint1","Joint4", "Joint5", "Joint6",
                                "Joint_q", "Joint_h1", "Joint_h2"};

            joint_state.position.push_back(received_data1->joints.rax_2);
            joint_state.position.push_back(received_data1->joints.rax_3);
            joint_state.position.push_back(received_data1->joints.rax_1);
            joint_state.position.push_back(received_data1->joints.rax_4);
            // joint_state.position.push_back(received_data2->joints.rax_1);
            joint_state.position.push_back(received_data1->joints.rax_5);
            // joint_state.position.push_back(received_data2->joints.rax_3);
            // joint_state.position.push_back(received_data2->joints.rax_2);  
            // joint_state.position.push_back(received_data2->joints.rax_4);  
            joint_state.position.push_back(received_data1->joints.rax_6);
            // joint_state.position.push_back(received_data2->joints.rax_5);
            // joint_state.position.push_back(received_data2->joints.rax_6);
            // 夹爪组关节(Joint_q/h1/h2)无硬件数据,发布固定值 0,使 MoveIt 机器人状态完整
            joint_state.position.push_back(0.0f); // Joint_q
            joint_state.position.push_back(0.0f); // Joint_h1
            joint_state.position.push_back(0.0f); // Joint_h2
            // for(auto pose:joint_state.position)
            // {
            //     std::cout<<pose<<std::endl;
            // }
            // 发布到 /joint_states 话题
            joint_state_publisher_->publish(joint_state);
            
        }
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotStatusSubscriber>());
    rclcpp::shutdown();
    return 0;
}
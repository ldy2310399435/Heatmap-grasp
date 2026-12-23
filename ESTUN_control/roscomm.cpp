#include "roscomm.h"
#include <unistd.h>

#include <thread>
#include <mutex>
#include <iomanip>  
using namespace Eigen;
extern General_6S* g_general_6s;
extern General_6S* g_general_6s_2;
using namespace std;
extern bool PowerStatus;
extern bool NeedPowerOn;
extern bool NeedPowerOff;
bool flag_jiazhua = 0;
bool flag_xipan = 0;
uint8_t part = 0 ;
uint8_t part1 = 0 ;

#define deg2rad(d) ((d)*M_PI/180.0)
#define rad_2_deg 180.0/M_PI
#define deg_2_rad M_PI/180.0
int n = 0, m = 0;
mutex mtx;
int send_joints(int fd, General_6S* robot)
{
	struct ROS_msg_joint_data message;
	//赋值
	message.header = {56,10,1,0};
	message.sequence_id = 0;
	//ROBOT REAL ACS
	//float robdata[12];
	double pos_cur_ang[6]; ///当前位置角度值,角度制
	for (int i = 0; i < 6; i++)
	{
		pos_cur_ang[i] = robot->getActPositionAngle(i); ///获取当前位置角度值
		//pos_cur_ang[i]=0;
	}
	message.joints = { (float)(pos_cur_ang[0]* M_PI/180.0), (float)(pos_cur_ang[1]* M_PI/180.0), (float)(pos_cur_ang[2]* M_PI/180.0), (float)(pos_cur_ang[3]* M_PI/180.0), (float)(pos_cur_ang[4]* M_PI/180.0), (float)(pos_cur_ang[5]* M_PI/180.0) };
	//message.joints = {0.5,0,0,0,0,0};
	//cout<<"ACS: "<<ActInc[0]<<" " <<ActInc[1]<<" "<< ActInc[2]<<" "<< ActInc[3]<<" "<< ActInc[4]<<" "<< ActInc[5]<< endl;
	message.ext_axes = { 0,0,0,0 };
	char buffer[SENDMAXBUF] = {};
	memset(buffer, '0', SENDMAXBUF);
	memcpy(buffer, &message, sizeof(message));
	int sendresult;
	sendresult=send(fd, buffer, sizeof(message),MSG_NOSIGNAL);//发送
	return sendresult;


}

int send_status(int fd)
{
	struct ROS_msg_robot_status message;
	//message.header = { 44,ROS_MSG_TYPE_STATUS, ROS_COM_TYPE_TOPIC, ROS_REPLY_TYPE_INVALID };
	message.header = { 44,13,1,0};
	message.sequence_id = 0;
	message.mode             = 1;
	message.e_stopped        = 0;
	message.drives_powered   = 0;
	message.error_code       = 0;
	message.in_error         = 0;
	message.in_motion        = 2;
	char buffer[SENDMAXBUF] = {};
	memset(buffer, '0', SENDMAXBUF);
	memcpy(buffer, &message, sizeof(message));
	int sendresult;
	sendresult=send(fd, buffer, sizeof(message),MSG_NOSIGNAL);//发送
	return sendresult;


}

int send_reply(int fd)
{
	struct ROS_msg_header message;
	message = {12,11,3,1};
	char buffer[SENDMAXBUF] = {};
	memset(buffer, '0', SENDMAXBUF);
	memcpy(buffer, &message, sizeof(message));
	int sendresult;
	sendresult=send(fd, buffer, sizeof(message),MSG_NOSIGNAL);//发送
	return sendresult;
}

void ros_move_test(msg_joint_data* ROS_joint_trajectory, int tra_len, General_6S* robot)
{
	VectorXd target_point_joint_test(6); ///目标位置,角度制
	VectorXd origin_point_joint_test(6); ///初始位置,角度制
	VectorXd vel_current_joint_test(6);	 ///当前速度,角度制
	VectorXd acc_current_joint_test(6);	 ///当前加速度,角度制
	VectorXd vel_target_joint_test(6);	 ///当前速度,角度制
	VectorXd acc_target_joint_test(6);	 ///当前加速度,角度制
	double pos_cur_ang[6];				 ///当前位置角度值,角度制
	double Ts_joint_test = 0.001;					  ///设置运动周期
	double velPerc_joint_test = 10;					  ///设置速度百分比
	double accPerc_joint_test = 10;					  ///设置加速度百分比
	double decPerc_joint_test = 10;					  ///设置减速度百分比
	double jerkPerc_joint_test = 10;					  ///设置雅可比速度百分比
	std::deque<double> trajectory_joint_test;
	for (int j = 0; j < tra_len-1; j++)
	{
		origin_point_joint_test[0] = ROS_joint_trajectory[j].joints.rax_1 * rad_2_deg; ///当前位置作为起始位置
		origin_point_joint_test[1] = ROS_joint_trajectory[j].joints.rax_2 * rad_2_deg;
		origin_point_joint_test[2] = ROS_joint_trajectory[j].joints.rax_3 * rad_2_deg;
		origin_point_joint_test[3] = ROS_joint_trajectory[j].joints.rax_4 * rad_2_deg;
		origin_point_joint_test[4] = ROS_joint_trajectory[j].joints.rax_5 * rad_2_deg;
		origin_point_joint_test[5] = ROS_joint_trajectory[j].joints.rax_6 * rad_2_deg;
		target_point_joint_test(0) = ROS_joint_trajectory[j+1].joints.rax_1 * rad_2_deg;
		target_point_joint_test(1) = ROS_joint_trajectory[j+1].joints.rax_2 * rad_2_deg;
		target_point_joint_test(2) = ROS_joint_trajectory[j+1].joints.rax_3 * rad_2_deg;
		target_point_joint_test(3) = ROS_joint_trajectory[j+1].joints.rax_4 * rad_2_deg;
		target_point_joint_test(4) = ROS_joint_trajectory[j+1].joints.rax_5 * rad_2_deg;
		target_point_joint_test(5) = ROS_joint_trajectory[j+1].joints.rax_6 * rad_2_deg; ///从当前位置开始运动固定角度
		vel_current_joint_test << ROS_joint_trajectory[j].rob_vel.rax_1 * rad_2_deg, ROS_joint_trajectory[j].rob_vel.rax_2* rad_2_deg, ROS_joint_trajectory[j].rob_vel.rax_3* rad_2_deg, ROS_joint_trajectory[j].rob_vel.rax_4* rad_2_deg, ROS_joint_trajectory[j].rob_vel.rax_5* rad_2_deg, ROS_joint_trajectory[j].rob_vel.rax_6* rad_2_deg;		  ///设置当前速度
		acc_current_joint_test << ROS_joint_trajectory[j].rob_acc.rax_1 * rad_2_deg, ROS_joint_trajectory[j].rob_acc.rax_2* rad_2_deg, ROS_joint_trajectory[j].rob_acc.rax_3* rad_2_deg, ROS_joint_trajectory[j].rob_acc.rax_4* rad_2_deg, ROS_joint_trajectory[j].rob_acc.rax_5* rad_2_deg, ROS_joint_trajectory[j].rob_acc.rax_6* rad_2_deg;		  ///设置当前加速度
		vel_target_joint_test << ROS_joint_trajectory[j+1].rob_vel.rax_1 * rad_2_deg, ROS_joint_trajectory[j+1].rob_vel.rax_2* rad_2_deg, ROS_joint_trajectory[j+1].rob_vel.rax_3* rad_2_deg, ROS_joint_trajectory[j+1].rob_vel.rax_4* rad_2_deg, ROS_joint_trajectory[j+1].rob_vel.rax_5* rad_2_deg, ROS_joint_trajectory[j+1].rob_vel.rax_6* rad_2_deg;		  ///设置当前速度
		acc_target_joint_test << ROS_joint_trajectory[j+1].rob_acc.rax_1 * rad_2_deg, ROS_joint_trajectory[j+1].rob_acc.rax_2* rad_2_deg, ROS_joint_trajectory[j+1].rob_acc.rax_3* rad_2_deg, ROS_joint_trajectory[j+1].rob_acc.rax_4* rad_2_deg, ROS_joint_trajectory[j+1].rob_acc.rax_5* rad_2_deg, ROS_joint_trajectory[j+1].rob_acc.rax_6* rad_2_deg;		  ///设置当前加速度

																																																																				  ///计算关节插补
		//g_general_6s->move_joint_interp(target_point_joint_test,
		//	origin_point_joint_test, vel_current_joint_test, acc_current_joint_test, Ts_joint_test, velPerc_joint_test,
		//	accPerc_joint_test, decPerc_joint_test, jerkPerc_joint_test, trajectory_joint_test);
		robot->five_move_joint_interp(origin_point_joint_test, vel_current_joint_test, acc_current_joint_test,
			target_point_joint_test, vel_target_joint_test, acc_target_joint_test,
			0.001, (ROS_joint_trajectory[j + 1].time - ROS_joint_trajectory[j].time) / 1000, 6, trajectory_joint_test);
	}

	if (!PowerStatus) ///判断使能状态
		NeedPowerOn = 1;			  ///开启使能
	//for (int i = 0; i < trajectory_joint_test.size(); i++) {
	//	std::cout << trajectory_joint_test[i] << " ";
	//}
	//putchar('\n');
	//sleep(2);
	///插补轨迹写入运动队列
	//printf("1=run\n");
	//if(int ch=getchar()=='1')
	//{
	robot->set_angle_deque(trajectory_joint_test); ///设置运动轨迹
	double cur_angle_double[6];
	double cur_angle_tor[6];
	while (PowerStatus) ///循环检测使能状态
	{
		for (int i = 0; i < 6; i++)
		{
			cur_angle_double[i] = robot->getActPositionAngle(i); ///获取当前位置角度值
			//cur_angle_tor[i] = g_general_6s->get_actual_torque(i); ///获取当前位置转矩值
		}

		printf("joint_move_test %lf %lf %lf %lf %lf %lf \n", cur_angle_double[0], cur_angle_double[1], cur_angle_double[2], cur_angle_double[3], cur_angle_double[4], cur_angle_double[5]);
		//printf("tor %lf %lf %lf %lf %lf %lf \n", cur_angle_tor[0], cur_angle_tor[1], cur_angle_tor[2], cur_angle_tor[3], cur_angle_tor[4], cur_angle_tor[5]);

		if (robot->get_angle_deque().empty() && PowerStatus) ///判断运动状态
		{
			//NeedPowerOff = 1;
			break;
			}
		sleep(1);
	}
	//}
}
void motion(General_6S* robot, int port) {
	const int server_motion_port = port;
	int socket_fd = socket(AF_INET, SOCK_STREAM, 0);
	if (socket_fd == -1) {
			cout << "socket failed " << endl;
			exit(1);
		}
	int opt = 1;
	setsockopt(socket_fd,SOL_SOCKET,SO_REUSEADDR,&opt,sizeof( opt ));
	struct sockaddr_in addr;
	addr.sin_family = AF_INET;
	addr.sin_port = htons(server_motion_port);
	addr.sin_addr.s_addr = INADDR_ANY;
	int res = bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr));
	if (res == -1) {
		cout << port << " bind failed " << endl;
		exit(-1);
	}
	cout << port << " port bind success" << endl;
	listen(socket_fd, 30);
	struct sockaddr_in client;
	socklen_t len = sizeof(client);
	while(1)
	{
	int fd = accept(socket_fd, (struct sockaddr*)&client, &len);
	if (fd == -1) {
		cout << "accept error" << endl;
		exit(-1);
	}
	char* ip = inet_ntoa(client.sin_addr);
	cout << "client[" << ip << "]connect success" << endl;
	sleep(5);
	int tra_len;
	int i=-1;
	struct msg_joint_data ROS_joint_trajectory[100];
	while(1)
	{
		char buffer[RECVMAXBUF] = {};
		int length = read(fd, buffer, sizeof(buffer));
		if(length<=0)
		{
			cout<< port << " port is disconnected"<<endl;
			break;
		}
		//memset(&ROS_joint_trajectory[i], 0, sizeof(ROS_joint_trajectory[0]));
		i++;
		memcpy(&ROS_joint_trajectory[i], buffer, sizeof(ROS_joint_trajectory[i]));
		cout<<i<<endl;
		printf("%d,%d,%d,%d,%d,%d,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n",ROS_joint_trajectory[i].header.msg_length,ROS_joint_trajectory[i].header.msg_type,ROS_joint_trajectory[i].header.comm_type,ROS_joint_trajectory[i].header.reply_code,ROS_joint_trajectory[i].robot_id,ROS_joint_trajectory[i].sequence_id,ROS_joint_trajectory[i].valid_fields,ROS_joint_trajectory[i].time,ROS_joint_trajectory[i].joints.rax_1,ROS_joint_trajectory[i].joints.rax_2,ROS_joint_trajectory[i].joints.rax_3,ROS_joint_trajectory[i].joints.rax_4,ROS_joint_trajectory[i].joints.rax_5,ROS_joint_trajectory[i].joints.rax_6,ROS_joint_trajectory[i].ext_axes.eax_a,ROS_joint_trajectory[i].ext_axes.eax_b,ROS_joint_trajectory[i].ext_axes.eax_c,ROS_joint_trajectory[i].ext_axes.eax_d,ROS_joint_trajectory[i].rob_vel.rax_1,ROS_joint_trajectory[i].rob_vel.rax_2,ROS_joint_trajectory[i].rob_vel.rax_3,ROS_joint_trajectory[i].rob_vel.rax_4,ROS_joint_trajectory[i].rob_vel.rax_5,ROS_joint_trajectory[i].rob_vel.rax_6,ROS_joint_trajectory[i].ext_vel.eax_a,ROS_joint_trajectory[i].ext_vel.eax_b,ROS_joint_trajectory[i].ext_vel.eax_c,ROS_joint_trajectory[i].ext_vel.eax_d,ROS_joint_trajectory[i].rob_acc.rax_1,ROS_joint_trajectory[i].rob_acc.rax_2,ROS_joint_trajectory[i].rob_acc.rax_3,ROS_joint_trajectory[i].rob_acc.rax_4,ROS_joint_trajectory[i].rob_acc.rax_5,ROS_joint_trajectory[i].rob_acc.rax_6,ROS_joint_trajectory[i].ext_acc.eax_a,ROS_joint_trajectory[i].ext_acc.eax_b,ROS_joint_trajectory[i].ext_acc.eax_c,ROS_joint_trajectory[i].ext_acc.eax_d);
	
	while(length>152)
		{
			//cout<<i<<endl;
			i++;
			memmove(buffer,buffer+152,sizeof(buffer)-152);	
			memcpy(&ROS_joint_trajectory[i], buffer, sizeof(ROS_joint_trajectory[i]));
			while(ROS_joint_trajectory[i].header.msg_length!=148)
			{
				memmove(buffer,buffer+1,sizeof(buffer)-1);
				memcpy(&ROS_joint_trajectory[i], buffer, sizeof(ROS_joint_trajectory[i]));
			}
			cout<<i<<endl;
			printf("%d,%d,%d,%d,%d,%d,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n",ROS_joint_trajectory[i].header.msg_length,ROS_joint_trajectory[i].header.msg_type,ROS_joint_trajectory[i].header.comm_type,ROS_joint_trajectory[i].header.reply_code,ROS_joint_trajectory[i].robot_id,ROS_joint_trajectory[i].sequence_id,ROS_joint_trajectory[i].valid_fields,ROS_joint_trajectory[i].time,ROS_joint_trajectory[i].joints.rax_1,ROS_joint_trajectory[i].joints.rax_2,ROS_joint_trajectory[i].joints.rax_3,ROS_joint_trajectory[i].joints.rax_4,ROS_joint_trajectory[i].joints.rax_5,ROS_joint_trajectory[i].joints.rax_6,ROS_joint_trajectory[i].ext_axes.eax_a,ROS_joint_trajectory[i].ext_axes.eax_b,ROS_joint_trajectory[i].ext_axes.eax_c,ROS_joint_trajectory[i].ext_axes.eax_d,ROS_joint_trajectory[i].rob_vel.rax_1,ROS_joint_trajectory[i].rob_vel.rax_2,ROS_joint_trajectory[i].rob_vel.rax_3,ROS_joint_trajectory[i].rob_vel.rax_4,ROS_joint_trajectory[i].rob_vel.rax_5,ROS_joint_trajectory[i].rob_vel.rax_6,ROS_joint_trajectory[i].ext_vel.eax_a,ROS_joint_trajectory[i].ext_vel.eax_b,ROS_joint_trajectory[i].ext_vel.eax_c,ROS_joint_trajectory[i].ext_vel.eax_d,ROS_joint_trajectory[i].rob_acc.rax_1,ROS_joint_trajectory[i].rob_acc.rax_2,ROS_joint_trajectory[i].rob_acc.rax_3,ROS_joint_trajectory[i].rob_acc.rax_4,ROS_joint_trajectory[i].rob_acc.rax_5,ROS_joint_trajectory[i].rob_acc.rax_6,ROS_joint_trajectory[i].ext_acc.eax_a,ROS_joint_trajectory[i].ext_acc.eax_b,ROS_joint_trajectory[i].ext_acc.eax_c,ROS_joint_trajectory[i].ext_acc.eax_d);
			length-=152;
		}
		if((int)ROS_joint_trajectory[i].sequence_id==-3)
		{
			tra_len=i+1;
 			i=0;
			ros_move_test(ROS_joint_trajectory, tra_len, robot);
 			cout<<"len"<<tra_len<<endl;
 			//send_reply(fd);
		}
		/*
		if((int)ROS_joint_trajectory[i].header.comm_type==2)
		{
 			i=0;
			send_reply(fd);
		}*/
	}
	close(fd);
	}
	close(socket_fd);
}



void statement(General_6S* robot,int port)
{
	const int server_statement_port = port;
	const double update_rate = 0.1;
	int socket_fd = socket(AF_INET, SOCK_STREAM, 0);
	if (socket_fd == -1) {
			cout << "socket failed " << endl;
			exit(1);
		}
	int opt = 1;
	setsockopt(socket_fd,SOL_SOCKET,SO_REUSEADDR,&opt,sizeof( opt ));
	struct sockaddr_in addr;
	addr.sin_family = AF_INET;
	addr.sin_port = htons(server_statement_port);
	//addr.sin_addr.s_addr = inet_addr("192.168.186.132");INADDR_ANY
	addr.sin_addr.s_addr = INADDR_ANY;
	int res = bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr));
	if (res == -1) {
		cout << port << " port bind failed " << endl;
		exit(-1);
	}
	cout << port << " port bind success" << endl;
	listen(socket_fd, 30);
	struct sockaddr_in client;
	socklen_t len = sizeof(client);
	while(1)
	{
	int fd = accept(socket_fd, (struct sockaddr*)&client, &len);
	if (fd == -1) {
		cout << "accept error" << endl;
		exit(-1);
	}
	char* ip = inet_ntoa(client.sin_addr);
	cout << "client[" << ip << "]connect success" << endl;
	sleep(5);
	int sendres;
	while (1) {


		//struct ROS_msg buf;
		sendres=send_joints(fd, robot);
		//send_status(fd);
		if(sendres<=0)
		{
			cout<<port<<" port is disconnected"<<endl;
			break;
		}
		usleep(update_rate*1000*1000);


	}
	close(fd);
	}
	close(socket_fd);
}


void RS485_control() {
    const int server_motion_port = 11004;
    int socket_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (socket_fd == -1) {
        cout << "socket创建失败" << endl;
        exit(1);
    }
    
    // 设置socket选项
    int opt = 1;
    setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    // 绑定端口
    struct sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server_motion_port);
    addr.sin_addr.s_addr = INADDR_ANY;
    
    if (bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr)) == -1) {
        cout << "11004端口绑定失败" << endl;
        exit(-1);
    }
    
    cout << "11004端口绑定成功" << endl;
    listen(socket_fd, 30);
    
    struct sockaddr_in client;
    socklen_t len = sizeof(client);
    
    while(1) {
        int fd = accept(socket_fd, (struct sockaddr*)&client, &len);
        if (fd == -1) {
            cout << "接受连接错误" << endl;
            continue;  // 不退出，继续等待新连接
        }
        
        char* ip = inet_ntoa(client.sin_addr);
        cout << "来自 " << ip << " 的连接已建立" << endl;
        
        while(1) {
            uint8_t received_gripper = 0b00000000;
            int length = read(fd, &received_gripper, sizeof(uint8_t));
            
            if(length <= 0) {
                cout << "11004端口连接已断开" << endl;
                break;
            }
            
            cout << "收到夹爪指令: " << received_gripper << endl;
			part = received_gripper;
			cout << "part: 0x" << hex << setfill('0') << setw(2) << static_cast<int>(part) << dec << endl; 
            // 设置标志位表示新数据到达
            flag_jiazhua = 1;
        }
        close(fd);
    }
    close(socket_fd);
}

void msc_io_control() {
    const int server_motion_port = 11005;
    int socket_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (socket_fd == -1) {
        cout << "socket创建失败" << endl;
        exit(1);
    }
    
    // 设置socket选项
    int opt = 1;
    setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    // 绑定端口
    struct sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server_motion_port);
    addr.sin_addr.s_addr = INADDR_ANY;
    
    if (bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr)) == -1) {
        cout << "11005端口绑定失败" << endl;
        exit(-1);
    }
    
    cout << "11005端口绑定成功" << endl;
    listen(socket_fd, 30);
    
    struct sockaddr_in client;
    socklen_t len = sizeof(client);
    
    while(1) {
        int fd = accept(socket_fd, (struct sockaddr*)&client, &len);
        if (fd == -1) {
            cout << "接受连接错误" << endl;
            continue;  // 不退出，继续等待新连接
        }
        
        char* ip = inet_ntoa(client.sin_addr);
        cout << "来自 " << ip << " 的连接已建立" << endl;
        
        while(1) {
            uint8_t received_msc_io = 0b00000000;
            int length = read(fd, &received_msc_io, sizeof(uint8_t));
            
            if(length <= 0) {
                cout << "11005端口连接已断开" << endl;
                break;
            }
            
            cout << "收到夹爪指令: " << received_msc_io << endl;
			part = received_msc_io;
			cout << "part: 0x" << hex << setfill('0') << setw(2) << static_cast<int>(part) << dec << endl; 
            // 设置标志位表示新数据到达
            flag_jiazhua = 1;
        }
        close(fd);
    }
    close(socket_fd);
}

int start_roscomm(){
    // for (int i = 1; i <= 2; i++){
		mtx.lock();
        cout << " ==== start_roscomm() ==== " << endl;
        thread a(statement, g_general_6s, 11002);
        thread b(motion, g_general_6s,11000);
		//thread c(statement, g_general_6s_2, 12002);
		//thread d(motion, g_general_6s_2, 12000);
		thread e(RS485_control);
		thread f(msc_io_control);
        usleep(100);
	mtx.unlock();
        a.join();
        b.join();
		//c.join();
		//d.join();
		e.join();
		f.join();
	// }
    return 0;
}

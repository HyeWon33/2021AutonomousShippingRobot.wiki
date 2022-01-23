# Manipulator

(설명할 때  OpenMANIPULATOR-X = 팔, TurtleBot3 = 터틀봇 이라고 말 하겠습니다.)

<img src="https://user-images.githubusercontent.com/52944554/150123788-efef25c4-4b62-41ec-967d-c642bde7c08d.jpg" width="400" height="400"/>

- 로보티즈의 OpenMANIPULATOR-X입니다. 
- ROBOTIS의 e-Manual을 보면 OpenMANIPULATOR-X 페이지가 있고 TurtleBot3 페이지가 있습니다. 저희는 터틀봇에 팔을 연결해서 사용하므로 터틀봇 페이지에 7.Manipulation 부분의 설명을 참고하세요.
- manipulator를 돌려보면서 오류가 많았습니다.





## 참고 자료



- 2020AutoDeliveryRobot git
  - https://github.com/qmrmqmrm/2020AutoDeliveryRobot.git
- 2021AutonomousShippingRobot git (2021 프로젝트)
  - https://github.com/HyeWon33/AutonomousShippingRobot.git

- ROBOTIS e-Manual TurtleBot3
  - https://emanual.robotis.com/docs/en/platform/turtlebot3/manipulation/

- TurtleBot3 Manipulation git
  - https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git
- Moveit
  - http://docs.ros.org/en/melodic/api/moveit_tutorials/html/index.html



## 명령어 설명
- roslaunch turtlebot3_manipulation_bringup turtlebot3_manipulation_bringup.launch
  - manipulator를 켜준다.

- roslaunch turtlebot3_manipulation_moveit_config move_group.launch
  - movegroup을 켜준다.

- rosrun test_turtle_mani test_turtle_mani
  - test_turtle_mani 실행

- rosrun test_turtle_mani test_turtle_mani_with_kine
  - test_turtle_mani_with_kine 실행




## 코드 설명


<img src="https://user-images.githubusercontent.com/52944554/150123117-43c409d5-4d99-41fc-93b9-c93556f92c6a.jpg" width="400" height="400"/>

- 코드는 팔을 gui로 동작하는 것의 코드가 turtlebot3_manipulation/turtlebot3_manipulation_gui/src/ 여기 위치에 있습니다. 그 코드들을 분석하여서 선배들이 2020AutoDeliveryRobot/test_turtle_mani/ 여기에 만드신 코드를 제가 바꿔서 다시 만들었습니다.



- test_turtle_mani : 동작하는 코드
- test_turtle_mani_with_kine : 무슨 동작을 해야 하는지 보내주는 코드

![KakaoTalk_20211222_022512669](https://user-images.githubusercontent.com/52944554/150116506-57096860-da30-4a97-bb88-10216e5ca17a.jpg)


```c++
//test_turtle_mani

#include "test_turtle_mani.hpp"
#include <std_msgs/String.h>
#include <std_msgs/Int32.h>
#include <iostream>

using namespace std; 

std::vector<double> kinematic_pose_sub;
ros::Publisher current_pose_pub;
ros::Publisher fin_act_pub;
ros::Publisher gripper_error_pub;
bool arrive_home;
int check_mode;

OpenMani::OpenMani()
:n("")
{
	joint_name.push_back("joint1");
	joint_name.push_back("joint2"); 
	joint_name.push_back("joint3"); 
	joint_name.push_back("joint4"); 
	
	// Move group arm
	planning_group_name = "arm";
	
	// Move group gripper
	planning_group_name2 = "gripper";
	
	move_group_ = new moveit::planning_interface::MoveGroupInterface(planning_group_name);
	move_group2_ = new moveit::planning_interface::MoveGroupInterface(planning_group_name2);
}


OpenMani::~OpenMani()
{
	if (ros::isStarted()) 
	{
		ros::shutdown();
		ros::waitForShutdown();
	}
}

bool OpenMani::setTaskSpacePath(std::vector<double> kinematics_pose, double path_time) //원하는 xyz로 팔 움직이게 하는 함수
{
	ROS_INFO("setTaskSpacePath");
	ros::AsyncSpinner spinner(1); 
	spinner.start();
	if(!kinematics_pose.empty()){
		geometry_msgs::Pose target_pose;
		target_pose.position.x = kinematics_pose.at(0) + 0.01; 
		target_pose.position.y = kinematics_pose.at(1);
		target_pose.position.z = kinematics_pose.at(2) + 0.01;
		
		move_group_->setPositionTarget(target_pose.position.x, target_pose.position.y, target_pose.position.z);
		ROS_INFO("x : %f\ny : %f\nz : %f", target_pose.position.x, target_pose.position.y, target_pose.position.z);
		moveit::planning_interface::MoveGroupInterface::Plan my_plan;
		bool success = (move_group_->plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
		if(!my_plan.trajectory_.joint_trajectory.points.empty()){
			if (success == false)
				return false;

			move_group_->move();

			spinner.stop();
			return true;
		}
	}
}

bool OpenMani::setJointSpacePath(std::vector<double> joint_angle, double path_time) //원하는 관절각으로 팔 움직이게 하는 함수
{
	ROS_INFO("setJointSpacePath");
	ros::AsyncSpinner spinner(1); 
	spinner.start();

	const robot_state::JointModelGroup* joint_model_group =
	move_group_->getCurrentState()->getJointModelGroup("arm");

	moveit::core::RobotStatePtr current_state = move_group_->getCurrentState();

	std::vector<double> joint_group_positions;
	current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);

	joint_group_positions[0] = joint_angle.at(0);  // radians
	joint_group_positions[1] = joint_angle.at(1);  // radians
	joint_group_positions[2] = joint_angle.at(2);  // radians
	joint_group_positions[3] = joint_angle.at(3);  // radians
	move_group_->setJointValueTarget(joint_group_positions);

	moveit::planning_interface::MoveGroupInterface::Plan my_plan;
	bool success = (move_group_->plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
	
	if (success == false)
		return false;

	move_group_->move();

	spinner.stop();
	return true;
}

bool OpenMani::setToolControl(std::vector<double> joint_angle) //gripper 제어하는 함수
{
	ROS_INFO("setToolControl");
	ros::AsyncSpinner spinner(1); 
	spinner.start();

	const robot_state::JointModelGroup* joint_model_group =
	move_group2_->getCurrentState()->getJointModelGroup("gripper");
    
	moveit::core::RobotStatePtr current_state = move_group2_->getCurrentState();

	std::vector<double> joint_group_positions;
	current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);

	
	joint_group_positions[0] = joint_angle.at(0);  // radians
	move_group2_->setJointValueTarget(joint_group_positions);

	moveit::planning_interface::MoveGroupInterface::Plan my_plan;
	bool success = (move_group2_->plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

	if (success == false)
		return false;

	move_group2_->move();

	spinner.stop();
	return true;

}

void OpenMani::updateRobotState() //팔의 상태를 업데이트 하는 함수
{
	ros::AsyncSpinner spinner(1); 
	spinner.start();

	std::vector<double> jointValues = move_group_->getCurrentJointValues();
	std::vector<double> jointValues2 = move_group2_->getCurrentJointValues();
	std::vector<double> temp_angle;
	std::vector<double> temp_position;
	std_msgs::Bool gripper_error;

	temp_angle.push_back(jointValues2.at(0));

    if(check_mode == 6){ //6번 : gripper 잡았나 못 잡았나 판단

		ROS_INFO("girpper value : %f", jointValues2.at(0));

		if((jointValues2.at(0)  >= -0.006) && (jointValues2.at(0) <= 0.005)) { //제대로 잡은 경우
			error.data = false;
		}
		else { //제대로 잡지 못한 경우
			error.data = true;
		} 
		
		ROS_INFO("error : %d", error.data);
		gripper_error_pub.publish(error);
	}

	geometry_msgs::Pose current_pose = move_group_->getCurrentPose().pose;  
	current_pose_pub.publish(current_pose); //현재 좌표를 전송한다.
}

void OpenMani::demoSequence()
{
	std::vector<double> joint_angle;
	std::vector<double> gripper_value;
	bool b;
    std_msgs::Bool finish_act;
	finish_act.data = true;

    ros::Duration(3.0).sleep(); 


    if(check_mode == 0){ //0번  : 대기
        ROS_INFO("wait 0");
        fin_act_pub.publish(finish_act); //finish_act를 pub한다.
    }


    else if(check_mode == 1){ //1번  : gripper open

        ROS_INFO("gripper open");

        gripper_value.push_back(0.01); 
        b = setToolControl(gripper_value);

        if(b == true){ 
			fin_act_pub.publish(finish_act); 
        }
    }
    else if(check_mode == 2){ //2번  : gripper close

        ROS_INFO("gripper close");

        gripper_value.push_back(-0.01);
        b = setToolControl(gripper_value);

        if(b == true){
			fin_act_pub.publish(finish_act);
        }
    }
    else if(check_mode == 3){ //3번  : 입력받은 xyz 좌표로 팔 이동
        ROS_INFO("move_to_aruco");

        b = setTaskSpacePath(kinematic_pose_sub, 2.0);
        
        if(b == true){
			fin_act_pub.publish(finish_act);
        }
    }
    else if(check_mode == 4){ //4번  : 물체 놓는 동작하는 각도
        ROS_INFO("joint_move_to_place");
        joint_angle.push_back(-0.003);
        joint_angle.push_back(0.540);
        joint_angle.push_back(-0.179);
        joint_angle.push_back(0.626);
        b = setJointSpacePath(joint_angle, 2.0);

        if(b == true){
			fin_act_pub.publish(finish_act);
        }
    }

    else if(check_mode == 5){ //5번  : home_pose
        ROS_INFO("home_pose");

        joint_angle.push_back(-0.002);
        joint_angle.push_back(-1.578);
        joint_angle.push_back(1.029);
        joint_angle.push_back(0.610);

        b = setJointSpacePath(joint_angle, 2.0);

        if(b == true){
			fin_act_pub.publish(finish_act);
        }
    }
}

void OpenMani::publishCallback(const ros::TimerEvent&) 
{
	updateRobotState();
	ROS_INFO("check_mode number : %d", check_mode);

	if (!kinematic_pose_sub.empty())
		demoSequence();
}

void PoseCallback(const geometry_msgs::Pose &msg){ //물체 xyz입력 받는다.

    kinematic_pose_sub.clear();

	kinematic_pose_sub.push_back(msg.position.x);
	kinematic_pose_sub.push_back(msg.position.y); 
	kinematic_pose_sub.push_back(msg.position.z);
}


void checkmode(const std_msgs::Int32& mgs) //번호 입력 받는다.
{
	check_mode = mgs.data;
}



int main(int argc, char **argv){
    
    ros::init(argc, argv,"test_turtle_mani");
    ros::AsyncSpinner spinner(1); 
    spinner.start();
	
    OpenMani OpenMani;
    if ( ! ros::master::check() )
	    return false;
	
    ros::NodeHandle nh("");

    ros::Subscriber sub_ = nh.subscribe("a_about_m_pos", 1, PoseCallback); //sub aruco xyz
    ros::Timer publish_timer = nh.createTimer(ros::Duration(1.0), &OpenMani::publishCallback, &OpenMani);
    ros::Subscriber sub = nh.subscribe("check_mode", 1, checkmode); 

    current_pose_pub = nh.advertise<geometry_msgs::Pose>("mani_pos", 1); //arm xyz pub
    gripper_error_pub = nh.advertise<std_msgs::Bool>("mani_error", 1); //gripper error
    fin_act_pub = nh.advertise<std_msgs::Bool>("fin_act", 1); //finish act pub


	while (ros::ok())
	{
		ros::spinOnce();
	}
	
}

```




~~~c++
//test_turtle_mani_with_kine

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <iostream>
#include <sstream>

using namespace std;

int Pick[5] = {1,3,2,5};
int Place[5] = {4,1,2,5};
int Wait[5] = {6,6,6,6};

int num; //Array number
string ppw; //pick or place or wait
bool fin_act_value; //한 동작 끝났다는 변수
bool fin_call; //모든 동작 끝났다는 변수

void ppw_value(const std_msgs::String& msg){ //지금 동작 해야하는 것 ppw에 받고 뭐 들어왔는지 출력
    ppw = msg.data;
    if(ppw == "pick") ROS_INFO("pick");
    else if(ppw == "Wait") ROS_INFO("wait");
    else if(ppw == "place")  ROS_INFO("place");
    else ROS_INFO("else");
}

void finish_act_value(const std_msgs::Bool& msg){ //한 동작 끝났다는 것을 받는다.
    fin_act_value = msg.data;
}

int main(int argc, char **argv){

    ROS_INFO("main");
    ros::init(argc, argv,"test_turtle_mani_with_kine");
    ros::NodeHandle nh;

    ros::Publisher chatter_pub = nh.advertise<std_msgs::Int32>("check_mode", 1);
    ros::Publisher fin_call_pubb = nh.advertise<std_msgs::Bool>("fin_call_pub", 1); 
    ros::Publisher gripper_error_check_pub = nh.advertise<std_msgs::Int32>("gripper_error_check", 1);
    ros::Subscriber ppw_sub = nh.subscribe("pick_or_place_pub", 1, ppw_value); 
    ros::Subscriber fin_act_sub = nh.subscribe("fin_act", 1, finish_act_value);

    fin_act_value = true; //처음에는 동작 해야하니까 기본값으 true로 

    std_msgs::Bool fin_call;
    fin_call.data = true;
    std_msgs::Bool gripper_error_check_value;
    gripper_error_check_value.data = false;

    std_msgs::Int32 check_num;

	ros::Rate loop_rate(10);
    
	while(ros::ok()){

        if(ppw == "pick"){
            if(fin_act_value){
                ros::Duration(4.0).sleep(); //place 처럼 이거 아래로 내려보기

                if(num >= 4){ //Pick[4] 이상
                    num = 0;
                    fin_call.data = true;
                    fin_call_pubb.publish(fin_call); //동작 다~~ 끝났다고 true 보내준다.
                    ROS_INFO("fin_call : %d", fin_call);
                    ROS_INFO("num == 4 fin_call_pub");
                    ppw = "out"; //ppw변수 바꿔놓는다.
                }
                else{ //Pick[0~3] 
                    check_num.data = Pick[num];
                    if(num == 2) ros::Duration(3.0).sleep(); 
                    //Pick[2] == 2 2번 동작은 gripper close인데 그 전 동작인 물체로 가는 동작이 시간이 걸려서 다음 동작을 조금 기다리게한다.
                    
                    num++; //배열 인덱스 값 +1
                    
                    fin_call.data = false; 
                    fin_call_pubb.publish(fin_call); //아직 동작이 다 끝나지 않아서 false를 보내준다. 
                    ROS_INFO("fin_call : %d", fin_call);

                    chatter_pub.publish(check_num); //지금 Pick[num]의 숫자 보내준다. test_turtle_mani로
                    ROS_INFO("check_num : %d", check_num);
                }

                fin_act_value = false; 
                //false로 안 바꾸면 계속 pick 동작 한다. 한 동작 다 하면 pick을 해야 해서 보낸 동작이 다 끝나서 다 끝났다고 보내주면 fin_act_value가 true가 되서 다시 동작을 하게 한다.
            }
        }
        if(ppw == "place"){
            if(fin_act_value){
                if(num >= 4){
                    num = 0;

                    fin_call.data = true;
                    fin_call_pubb.publish(fin_call);
                    ROS_INFO("fin_call : %d", fin_call);

                    ROS_INFO("num == 4 fin_call_pub");
                    ppw = "out";
                }
                else{
                    check_num.data = Place[num];
                    if(num == 1) ros::Duration(2.0).sleep();
                    
                    num++;

                    fin_call.data = false;
                    fin_call_pubb.publish(fin_call);

                    chatter_pub.publish(check_num);
                    ROS_INFO("check_num : %d", check_num);
                }
                fin_act_value = false;

                ros::Duration(4.0).sleep();
            }
        }
        if(ppw == "Wait"){ //Wait 들어오면 6 보낸다.
            num = 0;

            check_num.data = 6;

            chatter_pub.publish(check_num);
            ROS_INFO("check_num : %d", check_num);

            fin_call.data = false;
            fin_call_pubb.publish(fin_call);

            fin_act_value = true;
        }
        if(ppw == "wait"){ 
            check_num.data = 0;

            chatter_pub.publish(check_num);
            ROS_INFO("check_num : %d", check_num);

            fin_call.data = false;
            fin_call_pubb.publish(fin_call);
            
            fin_act_value = true;
        }
        ros::spinOnce();
        loop_rate.sleep();
	}
}
~~~

![KakaoTalk_20220119_202813753](https://user-images.githubusercontent.com/52944554/150123926-cb4d5895-e3b9-4204-b8b8-5ebc6d2572ce.gif)

_manipulator는 많은 오류가 있었습니다. 제가 코드를 이상하게 만들어서 오류가 생겼을 수 있는데 아무튼 오류가 많이 있었습니다. 로보티즈에 문의도 해봤는데 해결 방법 모르겠습니다. 쏘리_
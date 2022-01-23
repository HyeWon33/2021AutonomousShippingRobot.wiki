# Gmapping
## SLAM
SLAM이란 지도를 그림과 동시에 로봇의 위치를 추정하는 것을 말합니다.
SLAM에는 gmapping, catogtapher 등이 있습니다.

## slam_gmapping
catkin_ws/src 위치에 slam_gmapping 패키지를 받습니다.

``` 
git clone https://github.com/ros-perception/sla에m_gmapping.git
 ```

catkin_ws/src 위치에 navigation 패키지를 만듭니다.

``` 
catkin create pkg navigation --catkin-deps rospy std_msgs
 ```

turtlebot3_navigation 패키지를 다운받아 아래 그림과 같은 파일들을 navigation에 복사해 넣어줍니다.

![Screenshot from 2022-01-20 15-14-30](https://user-images.githubusercontent.com/74297568/150671488-194cd17a-4645-4017-a5eb-b3f54f55de45.png)

maps과 rviz 디렉토리 안에 있는 파일들은 다 삭제하고 launch 파일에서 turtlebot3_navigation.launch를 밑에 내용으로 바꾸고 gmapping.launch로 이름을 바꿔 저장한다.

![Screenshot from 2022-01-20 14-59-17](https://user-images.githubusercontent.com/74297568/150671574-23f88290-3db1-4b13-bf78-3649fc4ae258.png)
navigation/src 위치에 send_current_xyz.py 이름으로 현재위치를 pub하는 코드를 저장합니다.


``` python
#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Pose
import math
import tf

def main():
	rospy.init_node('send_current_xyz')
	listener = tf.TransformListener()
	pub = rospy.Publisher('current_xyz', Pose, queue_size=1)
	pub2 = rospy.Publisher('current_angle', Pose, queue_size=1)
	rate = rospy.Rate(20)

	while not rospy.is_shutdown():
		try:
            # tf로 로봇의 현재위치 좌표 구하기
			(trans,rot) = listener.lookupTransform('/map', '/base_link', rospy.Time(0)) 
		except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
			continue
		
        # 현재위치  xyz 좌표
		current_xyz = Pose()
		current_xyz.position.x = trans[0]
		current_xyz.position.y = trans[1]
		current_xyz.position.z = trans[2]
		
        # 현재위치의 각도 구하기
		current_angle = Pose()
		roll, pitch, yaw = tf.transformations.euler_from_quaternion(rot)
		current_angle.position.z = yaw
		

		print("x : {} y : {} z : {} angle.z : {} ".format(current_xyz.position.x, current_xyz.position.y, current_xyz.position.z, current_angle.position.z))
		pub.publish(current_xyz)
		pub2.publish(current_angle)
		rate.sleep()

if __name__ == '__main__':
	try:
		main()
	except rospy.ROSInterruptException:
		pass
```

#### Remote PC
```
roscore
```
```
roslaunch turtlebot3_bringup turtlebot3_remote.launch
```
#### Turtlebot PC
```
roslaunch turtlebot3_bringup turtlebot3_robot.launch
```
#### Remote PC
패키지 실행
```
rosrun gmapping slam_gmapping행
```
(새창)
```
rviz
```
![Screenshot from 2022-01-20 14-29-53](https://user-images.githubusercontent.com/74297568/150671957-c6d41bfd-f93f-463f-9b0e-f2f227f92d04.png)

왼쪽 하단의 add 버튼을 클릭합니다.

![Screenshot from 2022-01-20 14-30-58](https://user-images.githubusercontent.com/74297568/150671988-8a79c88e-7f9e-4219-bb85-f4c8b4c6ae9a.png)

By display type에서 RobotModel을 선택합니다.

![Screenshot from 2022-01-20 14-30-28](https://user-images.githubusercontent.com/74297568/150672085-535a6156-72f0-4b2e-83dc-3104fa895fb7.png)

Bytopic에서 Map과 LaserScan을 선택합니다.

그 후에 텔레오피를 실행하여 지도를 만듭니다.

(새창)
```
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
```

navigation/maps 위치에 이름은 map으로 저장합니다.

(새창)
```
rosrun map_saver map_saver -f map
```

rviz 왼쪽 상단에 있는 File -> Save Config As를 눌러 navigation/rviz 위치에 이름은 rviz로 저장합니다.

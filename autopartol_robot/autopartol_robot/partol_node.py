from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
import rclpy
import rclpy.time
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion,quaternion_from_euler
from autopartol_interfaces.srv import SpeechText
from sensor_msgs.msg import Image #消息接口
from cv_bridge import CvBridge #转换图像格式
import cv2 #保存图像

class PartolNode(BasicNavigator):
    def __init__(self,node_name='partol_node'):
        super().__init__(node_name)

        #声明参数
        self.declare_parameter('initial_point',[0.0, 0.0, 0.0]) #初始化点
        self.declare_parameter('target_points',[0.0, 0.0, 0.0,1.0, 1.0, 1.57]) #目标点（每三个一个点，所以有两个目标点）
        self.declare_parameter('img_save_path','')
        self.initial_point_=self.get_parameter('initial_point').value
        self.target_point_=self.get_parameter('target_points').value
        self.img_save_path_=self.get_parameter('img_save_path').value

        self.buffer_=Buffer()
        self.listener_=TransformListener(self.buffer_,self) #创建坐标发布器的对象

        self.speech_client_=self.create_client(SpeechText,'speech_text') #创建客户端，SpeechText是消息接口，speech_text是服务的名字

        self.cv_bridge_=CvBridge()
        self.latest_img_=None #初始化为空
        self.img_sub_=self.create_subscription(Image,'/camera_sensor/image_raw',self.img_callback,1)
    
    def img_callback(self,msg):
        self.latest_img_=msg

    def record_img(self):
        #保存图像
        if self.latest_img_ is not None:
            pose =self.get_current_pose()
            cv_image=self.cv_bridge_.imgmsg_to_cv2(self.latest_img_)
            path=f'{self.img_save_path_}img_{pose.translation.x:3.2f}_{pose.translation.y:3.2f}.png'
            cv2.imwrite(path,cv_image)

    def get_pose_by_xyyaw(self,x,y,yaw):
        """给定xyyaw返回PoseStamped对象"""
        pose=PoseStamped()
        pose.header.frame_id='map'
        pose.pose.position.x=x
        pose.pose.position.y=y
        #返回顺序是xyz
        quat=quaternion_from_euler(0,0,yaw) #转换后得到的 quat 是一个四元数
        pose.pose.orientation.x=quat[0]
        pose.pose.orientation.y=quat[1]
        pose.pose.orientation.z=quat[2]
        pose.pose.orientation.w=quat[3]
        return pose

    def init_robot_pose(self):
        """初始化机器人的位姿"""
        self.initial_point_=self.get_parameter('initial_point').value #获取参数值
        init_pose=self.get_pose_by_xyyaw(self.initial_point_[0],
                self.initial_point_[1],self.initial_point_[2])
        self.setInitialPose(init_pose)
        self.waitUntilNav2Active() #等待导航可用

    def get_target_points(self):
        """通过参数值获取目标点集合"""
        points=[]
        self.target_point_=self.get_parameter('target_points').value
        #三个一组进行切分
        for index in range(int(len(self.target_point_)/3)):
            x=self.target_point_[index*3]
            y=self.target_point_[index*3+1]
            yaw=self.target_point_[index*3+2]
            points.append([x,y,yaw])
            self.get_logger().info(f'获取到目标点{index}->{x},{y},{yaw}') 
        return points

    def nav_to_pose(self,target_point):
        """导航到目标点"""
        self.goToPose(target_point)  #创建动作客户端发送请求
        while not self.isTaskComplete():
            feedback=self.getFeedback()
            self.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
        result=self.getResult()
        self.get_logger().info(f'导航结果：{result}')

    def get_current_pose(self):
        """获取机器人当前的位置,使用TF获取"""
        while rclpy.ok():
            try:
                result=self.buffer_.lookup_transform('map','base_footprint',
                    rclpy.time.Time(seconds=0),rclpy.time.Duration(seconds=1.0)) # rclpy.time.Time(second=0)查询最新的
                transform=result.transform
                self.get_logger().info(f'平移：{transform.translation}')
                self.get_logger().info(f'旋转：{transform.rotation}')
                rotation_euler=euler_from_quaternion([
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                    transform.rotation.w])
                self.get_logger().info(f'旋转RPY：{rotation_euler}')
                return transform
            except Exception as e:
                self.get_logger().warn(f'获取坐标变换失败：原因{str(e)}')

    #请求服务端合成语音
    def speech_text(self,text):
        while not self.speech_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'语音合成服务未上线，等待中...')
        request=SpeechText.Request()
        request.text=text
        future=self.speech_client_.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            response =future.result()
            if response.result==True:
                self.get_logger().info(f'语音合成成功{text}')
            else:
                self.get_logger().info(f'语音合成失败{text}')
        else:
            self.get_logger().info(f'语音合成服务响应失败')


def main():
    rclpy.init()
    partol= PartolNode() #节点
    partol.speech_text('正在准备初始化位置')
    # rclpy.spin(partol) #采用ros2 param dump /partol_node自动生成参数时所需的
    partol.init_robot_pose()
    partol.speech_text('初始化位置完成')

    while rclpy.ok():
        points=partol.get_target_points()
        for point in points:
            x,y,yaw=point[0],point[1],point[2]
            target_pose=partol.get_pose_by_xyyaw(x,y,yaw)
            partol.speech_text(f'正在准备前往{x},{y}目标点')
            partol.nav_to_pose(target_pose)
            partol.speech_text(f'已经到达目标点{x},{y}，正在准备记录图像')
            partol.record_img()
            partol.speech_text(f'图像记录完成')
    rclpy.shutdown()


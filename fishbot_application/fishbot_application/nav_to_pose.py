from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy

def main():
    rclpy.init()
    nav=BasicNavigator() #节点
    nav.waitUntilNav2Active() #等待导航可用
    goal_pose=PoseStamped()
    goal_pose.header.frame_id="map"
    goal_pose.header.stamp=nav.get_clock().now().to_msg() #时间戳（使用导航节点的当前时间）
    goal_pose.pose.position.x=2.0
    goal_pose.pose.position.y=1.0
    goal_pose.pose.orientation.w=1.0 # 初始朝向（四元数，w=1表示与地图朝向一致，无旋转
    nav.goToPose(goal_pose)  #创建动作客户端发送请求
    while not nav.isTaskComplete():
        feedback=nav.getFeedback()
        nav.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
    result=nav.getResult()
    nav.get_logger().info(f'导航结果：{result}')


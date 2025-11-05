from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
"""
初始化机器人的导航系统并设置其在地图中的初始位姿
"""

def main():
    rclpy.init()
    nav=BasicNavigator() #节点
    init_pose=PoseStamped()
    init_pose.header.frame_id="map"
    init_pose.header.stamp=nav.get_clock().now().to_msg() #时间戳（使用导航节点的当前时间）
    init_pose.pose.position.x=0.0
    init_pose.pose.position.y=0.0
    init_pose.pose.orientation.w=1.0 # 初始朝向（四元数，w=1表示与地图朝向一致，无旋转
    nav.setInitialPose(init_pose)
    nav.waitUntilNav2Active() #等待导航可用
    rclpy.spin(nav)
    rclpy.shutdown()

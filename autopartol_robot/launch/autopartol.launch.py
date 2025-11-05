import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """产生launch描述"""
    #获取默认的urdf路径
    autopartol_robot_path=get_package_share_directory("autopartol_robot")
    default_partol_confog_path=autopartol_robot_path + '/config/partol.config.yaml'
    action_partol_node=launch_ros.actions.Node(
        package='autopartol_robot',
        executable='partol_node',
        output='screen',
        parameters=[default_partol_confog_path],
    )
    
    #启动rviz
    action_speaker_node=launch_ros.actions.Node(
        package='autopartol_robot',
        executable='speaker', 
        output='screen',
    )
    
    return launch.LaunchDescription([
        action_partol_node,
        action_speaker_node,

    ])
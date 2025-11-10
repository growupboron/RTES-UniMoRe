from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Exploration Node
        Node(
            package='autonomous_navigation',
            executable='exploration_node',
            name='exploration_node',
            output='screen',
            parameters=[]
        ),
        
        # Detection Node
        Node(
            package='autonomous_navigation',
            executable='detection_node',
            name='detection_node',
            output='screen',
            parameters=[]
        )
    ])
"""Explicit opt-in; no automatic recording, audio, or transcript logging."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    required=("database_path","robot_id","mode","clock_domain","clock_epoch",
              "map_id","map_revision")
    args=[DeclareLaunchArgument(name) for name in required]
    args.append(DeclareLaunchArgument("audition_namespace",default_value="audition"))
    args.append(DeclareLaunchArgument("use_sim_time",default_value="false"))
    args.append(DeclareLaunchArgument("revisit_enabled",default_value="false"))
    optional={"observer_frame":"","map_frame":"map","zones_path":"",
              "bearing_provider":"","metric_provider":""}
    args.extend(DeclareLaunchArgument(name,default_value=value) for name,value in optional.items())
    parameters={name:ParameterValue(LaunchConfiguration(name),value_type=str)
                for name in (*required,*optional)}
    parameters["use_sim_time"]=ParameterValue(LaunchConfiguration("use_sim_time"),value_type=bool)
    parameters["revisit_enabled"]=ParameterValue(LaunchConfiguration("revisit_enabled"),value_type=bool)
    return LaunchDescription(args+[Node(package="audition_memory",executable="memory_node",
        namespace=LaunchConfiguration("audition_namespace"),parameters=[parameters],
        output="screen")])

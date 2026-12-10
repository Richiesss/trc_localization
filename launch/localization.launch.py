"""位置推定（2段のEKF + navsat_transform + 向きの初期化）を起動する。

入力（引数で差し替え可）:
  lidar_odom_topic  LiDARオドメトリ（nav_msgs/Odometry）。既定 /localization/lidar/odom
                    odom_to_twist_node で速度（/localization/lidar/twist）にしてから EKF に入れる
  imu_topic         L2 内蔵 IMU（sensor_msgs/Imu）。既定 /unilidar/imu
  yaw_rate_source   向きの変わる速さの元：imu（L2 内蔵 IMU、既定）/ gyro（外付けジャイロ gyro_topic）
  gyro_topic        外付けジャイロ（sensor_msgs/Imu）。既定 /gyro/imu
  gnss_ns           GNSS ドライバ（gnss_fix）の名前空間。既定 ''（/gnss/best と /diagnostics を読む）
                    gnss_adapter_node で /localization/gnss/checked（精度を確かめた測位）と /localization/gnss/quality にまとめて使う
  車輪オドメトリ    /wheel/odometry（base_driver_node）
出力:
  /localization/odometry/local   odom 座標の位置（滑らか、ずれは残る）
  /localization/odometry/global  map 座標の位置（GNSS で補正済み）← 走行・制御履歴にはこちらを使う
  /localization/odometry/gps     GNSS を map 座標に直したもの
  /localization/gps/filtered     推定位置を緯度経度に戻したもの
  /localization/pose  /localization/odometry/global の位置・向き（geometry_msgs/PoseWithCovarianceStamped。ハード担当の設計資料の形）
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('trc_localization'), 'config', 'ekf.yaml'])
    use_sim_time = LaunchConfiguration('use_sim_time')
    lidar_odom = LaunchConfiguration('lidar_odom_topic')
    imu = LaunchConfiguration('imu_topic')
    gnss = '/localization/gnss/checked'

    common = {'use_sim_time': use_sim_time}
    # EKF・odom_to_twist には、傾きを打ち消した回転の速さ（imu_level_node）を入れる
    topics = {'odom0': '/localization/lidar/twist', 'imu0': '/localization/imu/level'}

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='rosbag 再生時は true（ros2 bag play --clock と組み合わせる）'),
        DeclareLaunchArgument('lidar_odom_topic', default_value='/localization/lidar/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/unilidar/imu'),
        DeclareLaunchArgument('yaw_rate_source', default_value='imu',
                              description='向きの変わる速さの元: imu（L2 内蔵 IMU）/ gyro（外付けジャイロ）'),
        DeclareLaunchArgument('gyro_topic', default_value='/gyro/imu'),
        DeclareLaunchArgument('gnss_ns', default_value='',
                              description='gnss_fix を名前空間付きで起動したときの名前空間（例 front）'),

        # GNSS ドライバ（gnss_fix）の出力を整える：精度が不明なら控えめな値で埋める・frame_id をそろえる
        Node(
            package='trc_localization', executable='gnss_adapter_node', name='gnss_adapter',
            namespace=LaunchConfiguration('gnss_ns'),
            parameters=[common],
            remappings=[('gnss/checked', '/localization/gnss/checked'), ('gnss/quality', '/localization/gnss/quality')],
        ),
        # IMU の回転の速さ → 水平面での向きの変わる速さ（坂の上で回っても向きがずれないように）
        Node(
            package='trc_localization', executable='imu_level_node', name='imu_level',
            parameters=[common, {'rate_source': LaunchConfiguration('yaw_rate_source')}],
            remappings=[('imu', imu), ('gyro', LaunchConfiguration('gyro_topic')), ('imu_level', '/localization/imu/level')],
        ),
        # LiDAR オドメトリ（位置）→ ローバー基準の速度。EKF には速度として入れる
        Node(
            package='trc_localization', executable='odom_to_twist_node', name='lidar_twist',
            parameters=[common],
            remappings=[('odometry', lidar_odom), ('twist', '/localization/lidar/twist'), ('imu', '/localization/imu/level'),
                        ('cmd_vel', '/cmd_vel'), ('lidar_degenerate', '/perception/lidar/degenerate'),
                        ('wheel_odom', '/wheel/odometry'), ('wheel_slip', '/localization/wheel/slip')],
        ),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_odom',
            parameters=[config, common, topics],
            remappings=[('odometry/filtered', '/localization/odometry/local'), ('set_pose', '/localization/set_pose')],
        ),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_map',
            parameters=[config, common, topics],
            remappings=[('odometry/filtered', '/localization/odometry/global'), ('set_pose', '/localization/set_pose')],
        ),
        Node(
            package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
            parameters=[config, common],
            remappings=[
                ('imu', '/localization/heading/imu'),
                ('gps/fix', gnss),
                ('odometry/filtered', '/localization/odometry/global'),
                ('odometry/gps', '/localization/odometry/gps'),
                ('gps/filtered', '/localization/gps/filtered'),
            ],
        ),
        Node(
            package='trc_localization', executable='localization_pose_node', name='localization_pose',
            parameters=[common],
            remappings=[('odometry', '/localization/odometry/global'), ('pose', '/localization/pose')],
        ),
        Node(
            package='trc_localization', executable='heading_init_node', name='heading_init',
            parameters=[config, common],
            remappings=[
                ('gnss/fix', gnss),
                ('odometry', '/localization/odometry/global'),
                ('heading/imu', '/localization/heading/imu'),
            ],
        ),
    ])

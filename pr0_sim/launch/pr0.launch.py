#!/usr/bin/env python3
"""Simulation du rover PR0 (Prototype 0, Rév. C) sur la piste de démonstration 1:3.

  ros2 launch pr0_sim pr0.launch.py [cran:=T3|T1] [gui:=true|false] [mission:=true|false] [meteo:=sec|chaud|humide] [rviz:=false|true] [port:=8765] [suivi:=false|true]

cran     : T3 (plantes <= 230 mm, buse à 300 mm, défaut) ou T1 (plantes <= 170 mm, buse à 240 mm)
gui      : fenêtre Gazebo (caméra embarquée incrustée)
meteo    : scénario climatique des capteurs du milieu : sec, chaud (défaut) ou humide (risque cercosporiose élevé)
mission  : false (défaut) : le rover attend à la station que l'opérateur clique « Lancer » dans le centre de commande ;
           true : le parcours démarre seul au lancement
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, ExecuteProcess, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MONDE = 'parcelle_pr0'


def ressources_rendu(pkg):
    """Gazebo Harmonic (gz-rendering 8) n'accepte pas de ciel personnalisé : il affiche toujours son skybox.dds.
    On lui donne un miroir de ses propres ressources (liens symboliques, rien n'est copié ni modifié dans /opt)
    où seul skybox.dds est remplacé par le ciel de la piste (models/pr0_ciel/ciel.dds, généré par outils/ciel.py).
    Renvoie le dossier à placer dans GZ_RENDERING_RESOURCE_PATH, ou None si l'installation n'est pas celle attendue."""
    import glob
    ciel = os.path.join(pkg, 'models', 'pr0_ciel', 'ciel.dds')
    sources = glob.glob('/opt/ros/*/opt/gz_rendering_vendor/share/gz/gz-rendering8') + glob.glob('/usr/share/gz/gz-rendering8')
    if not sources or not os.path.isfile(ciel):
        return None
    src, dst = sources[0], os.path.expanduser('~/.cache/pr0_sim/rendu')
    tex = os.path.join('ogre2', 'media', 'materials', 'textures')

    def lien(cible, nom):
        if os.path.islink(nom) or os.path.exists(nom):
            if os.path.islink(nom) and os.readlink(nom) == cible:
                return
            os.remove(nom)
        os.symlink(cible, nom)
    chemin = ''
    for partie in tex.split(os.sep):                 # niveaux ogre2 / media / materials / textures : dossiers réels
        base_src, chemin = os.path.join(src, chemin), os.path.join(chemin, partie)
        os.makedirs(os.path.join(dst, chemin), exist_ok=True)
        for e in os.listdir(base_src):
            if e != partie:
                lien(os.path.join(base_src, e), os.path.join(dst, os.path.dirname(chemin), e))
    for e in os.listdir(os.path.join(src, tex)):
        lien(os.path.join(src, tex, e) if e != 'skybox.dds' else ciel, os.path.join(dst, tex, e))
    return dst


def configurer(context):
    pkg = get_package_share_directory('pr0_sim')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    cran = LaunchConfiguration('cran').perform(context).upper()
    if cran not in ('T1', 'T3'):
        raise RuntimeError("cran doit valoir T1 ou T3")
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    mission = LaunchConfiguration('mission').perform(context).lower()
    monde = os.path.join(pkg, 'worlds', f'parcelle_pr0_{cran}.sdf')
    modele = os.path.join(pkg, 'models', f'pr0_{cran}', 'model.sdf')
    urdf = open(os.path.join(pkg, 'urdf', f'pr0_{cran}.urdf')).read()
    semis = os.path.join(pkg, 'config', 'plan_semis.yaml')
    commun = {'use_sim_time': True, 'cran': cran}

    actions = []
    rendu = ressources_rendu(pkg)
    if rendu:
        actions.append(SetEnvironmentVariable('GZ_RENDERING_RESOURCE_PATH', rendu))
    actions += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r -s -v2 {monde}', 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='log',
             arguments=['-world', MONDE, '-name', 'pr0', '-file', modele, '-x', '-0.55', '-y', '0.0', '-z', '0.003']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='pont_pr0', output='log',
             parameters=[{'use_sim_time': True}],
             remappings=[('/clock', '/pr0/horloge_gz')],   # horloge brute (500 Hz), espacée par le nœud horloge
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                 '/pr0/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/pr0/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                 '/pr0/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/pr0/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                 '/pr0/odom_verite@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/pr0/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 '/pr0/cmd/joint_wheel_left@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/cmd/joint_wheel_right@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/cmd/joint_steer_left@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/cmd/joint_steer_right@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/cmd/joint_gantry_x@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/cmd/joint_carriage_y@std_msgs/msg/Float64]gz.msgs.Double',
                 '/pr0/vision/annotee@sensor_msgs/msg/Image]gz.msgs.Image',
                 f'/world/{MONDE}/create@ros_gz_interfaces/srv/SpawnEntity',
                 f'/world/{MONDE}/remove@ros_gz_interfaces/srv/DeleteEntity',
             ]),
        Node(package='pr0_sim', executable='horloge', output='log', parameters=[{'periode': 0.01}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}],
             remappings=[('/joint_states', '/pr0/joint_states')]),
        Node(package='pr0_sim', executable='localisation', output='screen', parameters=[commun]),
        Node(package='pr0_sim', executable='pilote', output='screen', parameters=[commun]),
        Node(package='pr0_sim', executable='outil', output='screen', parameters=[commun, {'monde': MONDE}]),
        Node(package='pr0_sim', executable='obstacles', output='screen', parameters=[commun, {'monde': MONDE}]),
        Node(package='pr0_sim', executable='vision', output='screen', parameters=[commun, semis]),
        Node(package='pr0_sim', executable='milieu', output='screen',
             parameters=[commun, {'scenario': LaunchConfiguration('meteo').perform(context)}]),
        Node(package='pr0_sim', executable='bilan', output='screen',
             parameters=[commun, {'verite': os.path.join(pkg, 'worlds', f'verite_terrain_{cran}.json')}]),
        Node(package='pr0_sim', executable='console', output='screen',
             parameters=[commun, semis, {'port': int(LaunchConfiguration('port').perform(context))}]),
        TimerAction(period=6.0, actions=[
            Node(package='pr0_sim', executable='mission', output='screen',
                 parameters=[commun, semis, {'demarrer': mission == 'true'}])]),
    ]
    if gui:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f"-g -v2 --gui-config {os.path.join(pkg, 'config', 'gui_pr0.config')}",
                              'on_exit_shutdown': 'true'}.items()))
        if LaunchConfiguration('suivi').perform(context).lower() == 'true':
            # caméra de la vue 3D accrochée au rover (décalage arrière-gauche, en plongée)
            svc = 'gz service --timeout 3000 --reptype gz.msgs.Boolean'
            actions.append(TimerAction(period=12.0, actions=[ExecuteProcess(shell=True, output='log', cmd=[
                f"{svc} -s /gui/follow --reqtype gz.msgs.StringMsg --req 'data: \"pr0\"' && "
                f"{svc} -s /gui/follow/offset --reqtype gz.msgs.Vector3d --req 'x: -1.1, y: -0.95, z: 0.85'"])]))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log', parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('pr0_sim')
    return LaunchDescription([
        DeclareLaunchArgument('cran', default_value='T3', description='T3 (230 mm) ou T1 (170 mm)'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('meteo', default_value='chaud', description='scénario météo : sec | chaud | humide'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('suivi', default_value='false', description='vue 3D qui suit le rover'),
        DeclareLaunchArgument('port', default_value='8765', description='port du centre de commande web (127.0.0.1)'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        OpaqueFunction(function=configurer),
    ])

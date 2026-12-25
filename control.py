"""Launch the installed FaSim OCS2 plugin with a project-local description."""
import argparse
import shutil
import xml.etree.ElementTree as ET

import yaml
from layout import HERE, PLAN, HOME, HZ

RUN = HERE / '.run'
PARAMS = RUN / 'controllers.yaml'


def description():
    # The plugin looks up <robot>_description through ament and may write a
    # CppAD cache there. Keep both the cache and the model in this workspace.
    pkg = 'fr3_mobile_description'
    share = RUN / 'share' / pkg
    index = RUN / 'share/ament_index/resource_index/packages'
    for directory in [index, share/'config/ocs2', share/'urdf', share/'ocs2']:
        directory.mkdir(parents=True, exist_ok=True)
    (index/pkg).touch()
    shutil.copyfile(HERE/'config/task.info', share/'config/ocs2/task.info')
    model = HERE/'model/fr3_mobile.urdf'
    shutil.copyfile(model, share/'urdf/fr3_mobile.urdf')
    robot = ET.parse(model).getroot()
    movable = [j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed']
    if movable != PLAN:
        raise ValueError(f'URDF joint order mismatch: {movable}')
    sys = ET.SubElement(robot, 'ros2_control', name='Fr3Isaac', type='system')
    hw = ET.SubElement(sys, 'hardware')
    ET.SubElement(hw, 'plugin').text = 'topic_based_ros2_control/TopicBasedSystem'
    for key, val in {'joint_commands_topic': '/isaac/joint_command',
                     'joint_states_topic': '/isaac/joint_states',
                     'trigger_joint_command_threshold': '-1.0',
                     'initialize_commands_from_state': 'true'}.items():
        ET.SubElement(hw, 'param', name=key).text = val
    for name, q in zip(PLAN, HOME):
        j = ET.SubElement(sys, 'joint', name=name)
        ET.SubElement(j, 'command_interface', name='position')
        pos = ET.SubElement(j, 'state_interface', name='position')
        ET.SubElement(pos, 'param', name='initial_value').text = str(q)
        ET.SubElement(j, 'state_interface', name='velocity')
    params = {
        'controller_manager': {'ros__parameters': {
            'update_rate': HZ, 'use_sim_time': True,
            'ocs2_arm_controller': {'type':'ocs2_arm_controller/Ocs2ArmController'}}},
        'ocs2_arm_controller': {'ros__parameters': {
            'robot_name': 'fr3_mobile', 'joints': PLAN, 'info_file_name': 'task',
            'home_pos': HOME[:18], 'command_interfaces':['position'],
            'state_interfaces':['position', 'velocity'], 'update_rate': HZ,
            'mpc_frequency': HZ, 'future_time_offset': 0.02 * HZ,
            'hardware_latency': 0., 'cached_ob_state': False, 'use_sim_time': True}},
    }
    PARAMS.write_text(yaml.safe_dump(params, sort_keys=False))
    return ET.tostring(robot, encoding='unicode')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    doc = description()
    if args.check:
        import pinocchio as pin
        assert list(pin.buildModelFromUrdf(str(HERE/'model/fr3_mobile.urdf')).names)[1:] == PLAN
        from ament_index_python.packages import get_package_share_directory
        for name in ['fr3_mobile_description', 'ocs2_arm_controller', 'topic_based_ros2_control']:
            print(name, get_package_share_directory(name))
        return
    from launch import LaunchDescription, LaunchService
    from launch.actions import EmitEvent, RegisterEventHandler
    from launch.events import Shutdown
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                  remappings=[('joint_states','/isaac/joint_states')], parameters=[{'robot_description':doc, 'use_sim_time':True}], output='screen')
    cm = Node(package='controller_manager', executable='ros2_control_node',
              parameters=[str(PARAMS)], output='screen')
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=['ocs2_arm_controller',
                              '--controller-manager-timeout','120', '--switch-timeout','45',
                              '--param-file',str(PARAMS)], output='screen')
    def on_exit(event, context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='controller activation failed'))]
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_exit)),
        RegisterEventHandler(OnProcessExit(target_action=cm, on_exit=[EmitEvent(
            event=Shutdown(reason='controller manager stopped'))])), state, cm, spawner]))
    return service.run()


if __name__ == '__main__':
    raise SystemExit(main())

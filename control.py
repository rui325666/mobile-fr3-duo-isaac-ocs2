"""Launch the installed FaSim OCS2 plugin with a project-local description."""
import argparse
import shutil
import xml.etree.ElementTree as ET

import yaml
from layout import HERE, PLAN, HOME, HZ

RUN = HERE / '.run'
PARAMS = RUN / 'controllers.yaml'


def description(wbc=False):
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
    if wbc:
        # Model 4 supplies its own planar root via TF. Do not double-count it.
        for item in list(robot):
            if item.get('name') in {*PLAN[:3], 'fr3_world', 'base_x_link', 'base_y_link'}:
                robot.remove(item)
        planning = share/'urdf/fr3_mobile_wbc.urdf'
        import xacro
        source = planning.with_suffix('.urdf.xacro')
        ET.ElementTree(robot).write(source, encoding='utf-8', xml_declaration=True)
        planning.write_text(xacro.process_file(str(source)).toxml())
        shutil.copyfile(HERE/'config/wbc.info', share/'config/ocs2/wbc.info')
    joints = PLAN[3:] if wbc else PLAN
    home = HOME[3:18] if wbc else HOME[:18]
    controller = 'ocs2_wbc_controller' if wbc else 'ocs2_arm_controller'
    plugin = 'Ocs2WbcController' if wbc else 'Ocs2ArmController'
    sys = ET.SubElement(robot, 'ros2_control', name='Fr3Isaac', type='system')
    hw = ET.SubElement(sys, 'hardware')
    ET.SubElement(hw, 'plugin').text = 'topic_based_ros2_control/TopicBasedSystem'
    for key, val in {'joint_commands_topic': '/isaac/joint_command',
                     'joint_states_topic': '/isaac/joint_states',
                     'trigger_joint_command_threshold': '-1.0',
                     'initialize_commands_from_state': 'true'}.items():
        ET.SubElement(hw, 'param', name=key).text = val
    for name, q in zip(joints, home):
        j = ET.SubElement(sys, 'joint', name=name)
        ET.SubElement(j, 'command_interface', name='position')
        pos = ET.SubElement(j, 'state_interface', name='position')
        ET.SubElement(pos, 'param', name='initial_value').text = str(q)
        ET.SubElement(j, 'state_interface', name='velocity')
    params = {
        'controller_manager': {'ros__parameters': {
            'update_rate': HZ, 'use_sim_time': True,
            controller: {'type':f'{controller}/{plugin}'}}},
        controller: {'ros__parameters': {
            'robot_name': 'fr3_mobile', 'joints': joints, 'info_file_name': 'task',
            'home_pos': home, 'command_interfaces':['position'],
            'state_interfaces':['position', 'velocity'], 'update_rate': HZ,
            'mpc_frequency': HZ, 'future_time_offset': 0.02 * HZ,
            'hardware_latency': 0., 'cached_ob_state': False, 'use_sim_time': True}},
    }
    if wbc:
        params[controller]['ros__parameters'].update({
            'planning_urdf_variant': 'xacro',
            'planning_urdf_path': str(planning), 'info_file_name': 'wbc',
            'world_frame': 'world', 'mobile_base_tf_timeout_sec': 5.0,
            'fsm_default_humanoid_mode': 'HM_DUAL_BODY_FREE',
            'fsm_default_head_mode': 'HEAD_DISABLE', 'dds_publish_hz': float(HZ),
            'body_pose_from_current_state': True, 'thread_priority': 0,
            'home_1': list(home), 'home_2': list(home),
        })
    PARAMS.write_text(yaml.safe_dump(params, sort_keys=False, allow_unicode=True, width=4096))
    return ET.tostring(robot, encoding='unicode')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--wbc', action='store_true')
    args = parser.parse_args()
    controller = 'ocs2_wbc_controller' if args.wbc else 'ocs2_arm_controller'
    doc = description(args.wbc)
    if args.check:
        import pinocchio as pin
        full = pin.buildModelFromUrdf(str(HERE/'model/fr3_mobile.urdf'))
        if list(full.names)[1:] != PLAN:
            raise ValueError('Expected the full 18-coordinate model')
        if args.wbc:
            path = RUN/'share/fr3_mobile_description/urdf/fr3_mobile_wbc.urdf'
            model = pin.buildModelFromUrdf(str(path))
            if list(model.names)[1:] != PLAN[3:] or model.nq != 15:
                raise ValueError('Expected lift and two arms without virtual joints')
            for name in ['base_link', 'left_tcp', 'right_tcp', 'franka_spine_mounting_point']:
                if not model.existFrame(name):
                    raise ValueError(f'Missing WBC frame {name}')
            print('WBC model verified with 15 joint positions and an external planar base')
        from ament_index_python.packages import get_package_share_directory
        for name in ['fr3_mobile_description', controller, 'topic_based_ros2_control']:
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
                   arguments=[controller,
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

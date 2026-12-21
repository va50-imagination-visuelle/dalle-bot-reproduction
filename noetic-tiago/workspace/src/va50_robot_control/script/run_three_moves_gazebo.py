#!/usr/bin/env python3
"""Run the fork, plate, and knife actions in Gazebo in that order."""
import argparse
import json
import math
import os
import subprocess
import sys

import moveit_commander
import rospkg
import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import Pose

sys.path.insert(0, rospkg.RosPack().get_path('va50_robot_control') + '/script')
import pick_place_perception as perception


class StepFailed(RuntimeError):
    def __init__(self, script, result):
        super().__init__('{} failed with exit code {}'.format(script, result.returncode))
        self.output = result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', help='ObjectMove3DArray topic (default: /perception_va50/poses_3d)')
    parser.add_argument('--recorded-poses', action='store_true',
                        help='start the Gazebo publisher with the recorded perception targets')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--start-at', choices=('fork', 'plate', 'knife'), default='fork',
                        help='resume an interrupted sequence using updated perception poses')
    parser.add_argument('--plate-steps', type=int, default=20)
    parser.add_argument('--plate-step-mm', type=float, default=40.0)
    parser.add_argument('--fork-finger-overtravel-mm', type=float, default=3.0)
    parser.add_argument('--fork-strategy', choices=('slide', 'lift'), default='slide')
    parser.add_argument('--fork-table-slide', action='store_true',
                        help='start with a supported slide for the fork')
    parser.add_argument('--knife-grasp-along-mm', type=float, default=0.0)
    parser.add_argument('--knife-finger-overtravel-mm', type=float, default=4.0)
    parser.add_argument('--knife-lift-mm', type=float, default=15.0)
    parser.add_argument('--knife-max-target-offset-mm', type=float, default=150.0)
    parser.add_argument('--knife-reverse-grasp', action='store_true')
    parser.add_argument('--knife-strategy', choices=('detour', 'slide', 'lift'), default='detour')
    parser.add_argument('--knife-table-slide', action='store_true',
                        help='use the direct slide instead of the detour')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not 5 <= args.plate_step_mm <= 40:
        parser.error('--plate-step-mm must be between 5 and 40')
    if args.plate_steps < 1:
        parser.error('--plate-steps must be positive')
    args.topic = args.topic or ('/perception_va50/sequence_live_sim' if args.recorded_poses
                                else '/perception_va50/poses_3d')
    common = ['--topic', args.topic]
    if args.execute:
        common.append('--execute')

    accepted_targets = {}

    def run(script, extra):
        command = ['rosrun', 'va50_robot_control', script] + common + extra
        print('Running {}'.format(' '.join(command)), flush=True)
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, env=dict(os.environ, PYTHONUNBUFFERED='1')) as child:
            lines = []
            for line in child.stdout:
                lines.append(line)
                print(line, end='', flush=True)
            result = subprocess.CompletedProcess(command, child.wait(), ''.join(lines))
        if result.returncode:
            raise StepFailed(script, result)
        for line in result.stdout.splitlines():
            if line.startswith('VA50_TARGET '):
                target = json.loads(line[len('VA50_TARGET '):])
                accepted_targets[target['object']] = target
        return result.stdout

    rospy.init_node('run_three_moves_gazebo')
    publisher = None
    moveit_commander.roscpp_initialize(sys.argv)
    try:
        rospy.wait_for_service('/gazebo/get_model_state', timeout=30)
        rospy.wait_for_service('/compute_ik', timeout=30)
        service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        tools = perception.fork

        def read(name, frame=tools.PLANNING_FRAME):
            result = service(name, frame)
            if not result.success:
                raise RuntimeError(result.status_message)
            return result.pose

        def snapshot():
            return {name: read(name) for name in perception.SCENE_SIZES}

        def verify_base():
            distance, angle = tools.pose_error(read('tiago', 'world'), base_start)
            if distance > .005 or angle > math.radians(.5):
                raise RuntimeError('Mobile base moved during sequence')

        def verify_scene():
            verify_base()
            measured = snapshot()
            table = read('table_dining')
            surface = table.position.z + tools.TABLE_TOP_CENTER_Z + tools.TABLE_TOP_SIZE[2] / 2
            for name, pose in measured.items():
                size = perception.SCENE_SIZES[name]
                perception.validate_target(pose, pose, table, size, edge_margin=0.)
                if abs(pose.position.z - surface - size[2] / 2) > .003:
                    raise RuntimeError('{} is not resting on the tabletop'.format(name))
            for left, right in (('fork', 'plate'), ('fork', 'knife'), ('plate', 'knife')):
                if perception.rectangles_overlap(
                        measured[left], perception.SCENE_SIZES[left],
                        measured[right], perception.SCENE_SIZES[right], margin=.005):
                    raise RuntimeError('{} and {} are too close'.format(left, right))
            for name, target in accepted_targets.items():
                actual = measured[name]
                expected = target['position']
                position = math.hypot(actual.position.x - expected[0],
                                      actual.position.y - expected[1])
                if len(expected) == 3:
                    target_pose = Pose()
                    target_pose.position.x, target_pose.position.y, target_pose.position.z = expected
                    (target_pose.orientation.x, target_pose.orientation.y,
                     target_pose.orientation.z, target_pose.orientation.w) = target['orientation']
                    position, angle = tools.pose_error(actual, target_pose)
                    if angle > target['orientation_tolerance']:
                        raise RuntimeError('{} no longer has the accepted orientation'.format(name))
                if position > target['position_tolerance']:
                    raise RuntimeError('{} no longer respects its accepted target'.format(name))
                print('{}: accepted target error {:.1f} mm'.format(name, position * 1000), flush=True)
            scene = moveit_commander.PlanningSceneInterface(synchronous=True)
            if scene.get_attached_objects(list(perception.OBJECT_IDS.values())):
                raise RuntimeError('An object is still attached after placement')
            return measured

        base_start = read('tiago', 'world')
        initial = snapshot()
        if args.recorded_poses:
            if args.topic in dict(rospy.get_published_topics()):
                raise RuntimeError('The selected topic already has a publisher; use --topic without --recorded-poses')
            publisher = subprocess.Popen(
                ['rosrun', 'va50_robot_control', 'publish_simulated_scene_poses.py',
                 '--topic', args.topic],
                env=dict(os.environ, PYTHONUNBUFFERED='1'))

        if args.start_at == 'fork':
            fork_args = ['--object', 'fork', '--resume-supported', '--lift-mm', '20',
                         '--grasp-along-mm', '0',
                         '--finger-overtravel-mm', str(args.fork_finger_overtravel_mm)]
            if args.fork_table_slide or args.fork_strategy == 'slide':
                fork_args.append('--table-slide')
            attempts = [fork_args]
            if args.execute:
                for offset, reverse in ((-29, False), (0, True), (-29, True), (29, False)):
                    alternative = ['--object', 'fork', '--table-slide', '--resume-supported',
                                   '--grasp-along-mm', str(offset), '--finger-overtravel-mm', '4',
                                   '--max-target-offset-mm', '60']
                    if reverse:
                        alternative.append('--reverse-grasp')
                    attempts.append(alternative)
            for index, attempt in enumerate(attempts):
                try:
                    run('pick_place_perception.py', attempt)
                    break
                except StepFailed:
                    if index == len(attempts) - 1:
                        raise
                    verify_base()
                    run('pick_place_perception.py', ['--object', 'fork', '--release-supported'])
            if not args.execute:
                print('Fork preflight passed. Subsequent objects require the updated scene.')
                return 0
            verify_scene()
        if args.start_at in ('fork', 'plate'):
            if not args.execute:
                run('push_plate_gazebo.py', ['--reserve-knife-grasp'])
                return 0
            retries = 0
            for _ in range(args.plate_steps):
                try:
                    output = run('push_plate_gazebo.py', ['--reserve-knife-grasp',
                                                         '--step-mm', str(args.plate_step_mm)])
                except StepFailed as error:
                    if (retries < 4 and any(reason in error.output for reason in (
                            'Utensil moved', 'Plate push execution failed',
                            'Pre-contact execution failed', 'Lower to push height execution failed',
                            'No collision-free pre-contact pose', 'cannot be planned'))):
                        verify_base()
                        retries += 1
                        print('Plate push interrupted; replanning from the measured scene.',
                              flush=True)
                        args.plate_step_mm = min(args.plate_step_mm, 20.)
                        continue
                    # This failure is raised only after the pusher has retreated and
                    # risen. Retry in the other axis with a smaller movement.
                    if ('Plate did not advance enough along the push direction'
                            not in error.output or 'Raise after push planned'
                            not in error.output):
                        raise
                    if 'Plate push axis: x' in error.output:
                        alternate_axis = 'y'
                    elif 'Plate push axis: y' in error.output:
                        alternate_axis = 'x'
                    else:
                        raise
                    output = run('push_plate_gazebo.py',
                                 ['--reserve-knife-grasp', '--plate-axis', alternate_axis,
                                  '--step-mm', '10'])
                if 'Plate target reached:' in output:
                    break
            else:
                raise RuntimeError('Plate did not reach its adjusted target within the step limit')
            verify_scene()
        if args.knife_strategy == 'detour' and not args.knife_table_slide:
            knife_args = ['--max-target-offset-mm', str(args.knife_max_target_offset_mm),
                          '--finger-overtravel-mm', str(args.knife_finger_overtravel_mm)]
            for attempt in range(3 if args.execute else 1):
                try:
                    run('rearrange_knife_gazebo.py', knife_args)
                    break
                except StepFailed as error:
                    if (not args.execute or attempt == 2 or not any(reason in error.output for reason in (
                            'Knife push made no measured progress', 'Grasp descent', 'Pregrasp',
                            'Final pose outside tolerances', 'Slide contact lost',
                            'No collision-free tabletop slide step', 'Utensil is no longer supported',
                            'Gripper did not open', 'Utensil could not be freed', 'gripping region'))):
                        raise
                    verify_base()
                    print('Knife interrupted; recovering from the measured scene.', flush=True)
                    run('pick_place_perception.py', ['--object', 'knife', '--release-supported'])
        else:
            knife_args = ['--grasp-along-mm', str(args.knife_grasp_along_mm),
                          '--finger-overtravel-mm', str(args.knife_finger_overtravel_mm),
                          '--lift-mm', str(args.knife_lift_mm),
                          '--max-target-offset-mm', str(args.knife_max_target_offset_mm)]
            if args.knife_reverse_grasp:
                knife_args.append('--reverse-grasp')
            if args.knife_table_slide or args.knife_strategy == 'slide':
                knife_args.append('--table-slide')
            run('pick_place_perception.py', ['--object', 'knife'] + knife_args)
        if args.execute:
            final = verify_scene()
            expected = ('fork', 'plate', 'knife')[('fork', 'plate', 'knife').index(args.start_at):]
            if not set(expected).issubset(accepted_targets):
                raise RuntimeError('Missing placement verification for one or more requested objects')
            rospy.sleep(2.)
            verify_scene()
            for name in expected:
                movement, _ = tools.pose_error(final[name], initial[name])
                print('{}: net displacement {:.1f} mm'.format(name, movement * 1000), flush=True)
            print('Sequence succeeded: all requested placements verified.', flush=True)
    except (RuntimeError, rospy.ROSException) as error:
        print('Sequence stopped: {}'.format(error), file=sys.stderr)
        return 1
    finally:
        if publisher is not None:
            publisher.terminate()
            try:
                publisher.wait(timeout=5)
            except subprocess.TimeoutExpired:
                publisher.kill()
                publisher.wait()
        moveit_commander.roscpp_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

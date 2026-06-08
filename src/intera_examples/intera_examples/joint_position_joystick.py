# Copyright (c) 2013-2018, Rethink Robotics Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
SDK Joint Position Example: joystick
"""

import argparse
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import intera_external_devices
import intera_interface


def rotate(lst):
    """
    Rotates a list left.

    @param l: the list
    """
    if len(lst):
        v = lst[0]
        lst[:-1] = lst[1:]
        lst[-1] = v


def set_j(cmd, limb, joints, index, delta):
    """
    Set the selected joint to current pos + delta.

    @param cmd: the joint command dictionary
    @param limb: the limb to get the pos from
    @param joints: a list of joint names
    @param index: the index in the list of names
    @param delta: delta to update the joint by

    joint/index is to make this work in the bindings.
    """
    joint = joints[index]
    cmd[joint] = delta + limb.joint_angle(joint)


def map_joystick(node: Node, joystick, limb, gripper):
    def set_g(action):
        if gripper is not None:
            if action == 'close':
                gripper.close()
            elif action == 'open':
                gripper.open()
            elif action == 'calibrate':
                gripper.calibrate()

    limb_cmd = {}

    # available joints
    joints = limb.joint_names()

    # abbreviations
    def jhi(s):
        return joystick.stick_value(s) > 0

    def jlo(s):
        return joystick.stick_value(s) < 0

    bdn = joystick.button_down
    bup = joystick.button_up

    def print_help(bindings_list):
        print('Press Ctrl-C to quit.')
        for bindings in bindings_list:
            for test, _cmd, doc in bindings:
                if callable(doc):
                    doc = doc()
                print(f'{str(test[1][0])}: {doc}')

    bindings_list = []
    bindings = [
        ((jlo, ['leftStickHorz']), (set_j, [limb_cmd, limb, joints, 0, 0.1]), lambda: 'Increase ' + joints[0]),
        ((jhi, ['leftStickHorz']), (set_j, [limb_cmd, limb, joints, 0, -0.1]), lambda: 'Decrease ' + joints[0]),
        ((jlo, ['leftStickVert']), (set_j, [limb_cmd, limb, joints, 1, 0.1]), lambda: 'Increase ' + joints[1]),
        ((jhi, ['leftStickVert']), (set_j, [limb_cmd, limb, joints, 1, -0.1]), lambda: 'Decrease ' + joints[1]),
        ((jlo, ['rightStickHorz']), (set_j, [limb_cmd, limb, joints, 2, 0.1]), lambda: 'Increase ' + joints[2]),
        ((jhi, ['rightStickHorz']), (set_j, [limb_cmd, limb, joints, 2, -0.1]), lambda: 'Decrease ' + joints[2]),
        ((jlo, ['rightStickVert']), (set_j, [limb_cmd, limb, joints, 3, 0.1]), lambda: 'Increase ' + joints[3]),
        ((jhi, ['rightStickVert']), (set_j, [limb_cmd, limb, joints, 3, -0.1]), lambda: 'Decrease ' + joints[3]),
        ((bdn, ['leftBumper']), (rotate, [joints]), limb.name + ': cycle joint'),
        ((bdn, ['function1']), (print_help, [bindings_list]), 'help'),
        ((bdn, ['function2']), (print_help, [bindings_list]), 'help'),
    ]
    if gripper:
        bindings.extend([
            ((bdn, ['rightTrigger']), (set_g, ['close'], gripper), limb.name + ' gripper close'),
            ((bup, ['rightTrigger']), (set_g, ['open'], gripper), limb.name + ' gripper open'),
            ((bdn, ['btnLeft']), (set_g, ['calibrate'], gripper), 'right calibrate'),
        ])
    bindings_list.append(bindings)

    rate = node.create_rate(100)
    print_help(bindings_list)
    print('Press Ctrl-C to stop. ')

    while rclpy.ok():
        lh = joystick.stick_value('leftStickHorz')
        lv = joystick.stick_value('leftStickVert')
        print(f'sticks: lh={lh:.3f} lv={lv:.3f}', flush=True)
        for test, cmd, doc in bindings:
            if test[0](*test[1]):
                cmd[0](*cmd[1])
                if callable(doc):
                    print(doc(), flush=True)
                else:
                    print(doc, flush=True)
        if len(limb_cmd):
            limb.set_joint_positions(limb_cmd)
            limb_cmd.clear()
        rate.sleep()

    # while rclpy.ok():
    #     for (test, cmd, doc) in bindings:
    #         if test[0](*test[1]):
    #             cmd[0](*cmd[1])
    #             if callable(doc):
    #                 print(doc())
    #             else:
    #                 print(doc)
    #     if len(limb_cmd):
    #         limb.set_joint_positions(limb_cmd)
    #         limb_cmd.clear()
    #     rate.sleep()
    # return False


def main():
    import sys

    sys.stdout.reconfigure(line_buffering=True)

    # Parse args first, before rclpy
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt)
    required = parser.add_argument_group('required arguments')
    required.add_argument('-j', '--joystick', required=True, choices=['xbox', 'logitech', 'ps3'])
    parser.add_argument('-l', '--limb', dest='limb', default=None)
    args, _ = parser.parse_known_args()

    print('Initializing node... ')
    rclpy.init()
    node = rclpy.create_node('sdk_joint_position_joystick')

    rp = intera_interface.RobotParams(node)
    valid_limbs = rp.get_limb_names()
    if not valid_limbs:
        rp.log_message('Cannot detect any limb parameters on this robot. Exiting.', 'ERROR')
        return

    limb = args.limb if args.limb in valid_limbs else valid_limbs[0]

    if args.joystick == 'xbox':
        joystick = intera_external_devices.joystick.XboxController(node)
    elif args.joystick == 'logitech':
        joystick = intera_external_devices.joystick.LogitechController(node)
    elif args.joystick == 'ps3':
        joystick = intera_external_devices.joystick.PS3Controller(node)

    # All objects that call rclpy.spin_once internally must be constructed
    # before the executor starts — spin_once and a running executor conflict.
    print('Getting robot state... ')
    rs = intera_interface.RobotEnable(node)
    print('Enabling robot..', flush=True)
    rs.enable()

    limb_obj = intera_interface.Limb(node, limb)
    gripper = None
    try:
        gripper = intera_interface.Gripper(node, limb + '_gripper')
    except Exception:
        node.get_logger().info('Could not detect a connected electric gripper.')

    # Start executor only after all spin_once-based init is complete.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        map_joystick(node, joystick, limb_obj, gripper)
    except KeyboardInterrupt:
        pass
    finally:
        print('\nExiting example...')
        executor.shutdown()
        try:
            node.destroy_node()
        except BaseException:
            pass
        try:
            rclpy.shutdown()
        except BaseException:
            pass


if __name__ == '__main__':
    main()

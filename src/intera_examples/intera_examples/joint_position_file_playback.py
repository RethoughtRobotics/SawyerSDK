#!/usr/bin/env python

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
SDK Joint Position Example: file playback
"""

import argparse
import os
import sys
import threading
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import intera_interface


def try_float(x):
    try:
        return float(x)
    except ValueError:
        return None


def clean_line(line, names):
    """
    Cleans a single line of recorded joint positions

    @param line: the line described in a list to process
    @param names: joint name keys
    """
    # convert the line of strings to a float or None
    line = [try_float(x) for x in line.rstrip().split(',')]
    # zip the values with the joint names
    combined = zip(names[1:], line[1:])
    # take out any tuples that have a none value
    cleaned = [x for x in combined if x[1] is not None]
    # convert it to a dictionary with only valid commands
    command = dict(cleaned)
    right_command = {k: v for k, v in command.items() if k.startswith('right_')}
    return (command, right_command, line)


def map_file(node: Node, filename, limb, loops=1):
    """
    Loops through csv file

    @param filename: the file to play
    @param loops: number of times to loop
                  values < 0 mean 'infinite'

    Does not loop indefinitely, but only until the file is read
    and processed. Reads each line, split up in columns and
    formats each line into a controller command in the form of
    name/value pairs. Names come from the column headers
    first column is the time stamp
    """
    limb_interface = intera_interface.Limb(node, limb)
    has_gripper = True
    try:
        gripper = intera_interface.Gripper(node, limb + '_gripper')
    except (ValueError, OSError, TimeoutError):
        has_gripper = False
        node.get_logger().info('Could not detect a gripper attached to the robot')

    if has_gripper:
        if gripper.has_error():
            gripper.reboot()
        if not gripper.is_calibrated():
            gripper.calibrate()

    print(f'Playing back: {filename}')
    with open(filename, 'r') as f:
        lines = f.readlines()

    if len(lines) < 2:
        print('Error: recording file has no data rows.')
        return False

    keys = lines[0].rstrip().split(',')

    line = 0
    # If specified, repeat the file playback 'loops' number of times
    while loops < 1 or line < loops:
        i = 0
        line += 1
        print('Moving to start position...')
        _cmd, cmd_start, _raw = clean_line(lines[1], keys)
        limb_interface.move_to_joint_positions(cmd_start)
        start_time = node.get_clock().now()
        for values in lines[1:]:
            i += 1
            loopstr = str(loops) if loops > 0 else 'forever'
            sys.stdout.write(f'\r Record {i} of {len(lines) - 1}, loop {line} of {loopstr}')
            sys.stdout.flush()
            cmd, limb_cmd, values = clean_line(values, keys)

            target_duration = Duration(seconds=values[0])
            # command this set of commands until the next frame
            while (node.get_clock().now() - start_time) < target_duration:
                if not rclpy.ok():
                    print('\n Aborting - ROS shutdown')
                    return False
                if len(limb_cmd):
                    limb_interface.set_joint_positions(limb_cmd)
                if has_gripper and gripper.name in cmd:
                    gripper.set_position(cmd[gripper.name])
                time.sleep(0.01)
    return True


def main():
    """RSDK Joint Position Example: File Playback

    Uses Joint Position Control mode to play back a series of
    recorded joint and gripper positions.

    Run the joint_recorder.py example first to create a recording
    file for use with this example. This example uses position
    control to replay the recorded positions in sequence.

    Note: This version of the playback example simply drives the
    joints towards the next position at each time stamp. Because
    it uses Position Control it will not attempt to adjust the
    movement speed to hit set points "on time".
    """
    epilog = """
Related examples:
  joint_recorder.py; joint_trajectory_file_playback.py.
    """

    print('Initializing node...')

    rclpy.init()
    node = rclpy.create_node('sdk_joint_position_file_playback')

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    rp = intera_interface.RobotParams(node)
    valid_limbs = rp.get_limb_names()
    if not valid_limbs:
        rp.log_message(('Cannot detect any limb parameters on this robot. Exiting.'), 'ERROR')
        return
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt, description=main.__doc__, epilog=epilog)
    parser.add_argument('-f', '--file', metavar='PATH', required=True, help='path to input file')
    parser.add_argument(
        '-a',
        '--arm',
        dest='arm',
        default=valid_limbs[0],
        choices=valid_limbs,
        help='Arm on which to run the joint position file playback example.',
    )
    parser.add_argument(
        '-l', '--loops', type=int, default=1, help='number of times to loop the input file. 0=infinite.'
    )
    args = parser.parse_args()
    args.file = os.path.expanduser(args.file)

    print('Getting robot state... ')
    rs = intera_interface.RobotEnable(node)
    rs.state().enabled

    try:
        print('Enabling robot..')
        rs.enable()
        map_file(node, args.file, args.arm, args.loops)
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

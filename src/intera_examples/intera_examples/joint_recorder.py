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

import argparse
import os
import threading

import rclpy

import intera_interface
from intera_examples import JointRecorder


def main():
    """SDK Joint Recorder Example

    Record timestamped joint and gripper positions to a file for
    later play back.

    Run this example while moving the robot's arm and gripper
    to record a time series of joint and gripper positions to a
    new csv file with the provided *filename*. This example can
    be run in parallel with any other example or standalone
    (moving the arms in zero-g mode while pressing the cuff
    buttons to open/close grippers).

    You can later play the movements back using one of the
    *_file_playback examples.
    """
    epilog = """
Related examples:
  joint_position_file_playback.py; joint_trajectory_file_playback.py.
    """
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt, description=main.__doc__, epilog=epilog)
    required = parser.add_argument_group('required arguments')
    required.add_argument('-f', '--file', dest='filename', required=True, help='the file name to record to')
    parser.add_argument(
        '-r',
        '--record-rate',
        type=int,
        default=100,
        metavar='RECORDRATE',
        help='rate at which to record (default: 100)',
    )
    args = parser.parse_args()
    args.filename = os.path.expanduser(args.filename)

    print('Initializing node... ')

    rclpy.init()
    node = rclpy.create_node('sdk_joint_recorder')

    print('Getting robot state... ')
    rs = intera_interface.RobotEnable(node)
    print('Enabling robot... ')
    rs.enable()

    recorder = JointRecorder(node, args.filename, args.record_rate)

    record_thread = threading.Thread(target=recorder.record, daemon=True)
    record_thread.start()

    print('Recording. Press Ctrl-C to stop.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print('\nDone')
        recorder.stop()
        record_thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except BaseException:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except BaseException:
            pass


if __name__ == '__main__':
    main()

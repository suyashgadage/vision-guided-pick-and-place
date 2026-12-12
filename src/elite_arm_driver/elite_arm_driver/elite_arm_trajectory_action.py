#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from control_msgs.action import FollowJointTrajectory

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from elite_msgs.srv import StopMove
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

from .interpolate_five import get_five_fun, get_path_fun
import math
import time

class EliteArmTrajectoryAction():
    def __init__(self, ):
        self.get_logger().info("starting elite arm trajectory action")
        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'arm_controller/follow_joint_trajectory',
            execute_callback=self.execute_callback,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            handle_accepted_callback=self.handle_accepted_callback)
        self.interpolate_sample_time = 0.008
        self.stop_mov_cli = self.create_client(StopMove, 'stop_move_server')
        self.goal_handle_ = None

    def goal_callback(self, goal_):
        self.get_logger().info('Goal request recieved')
        self.goal = goal_
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        # Accepts or rejects a client request to cancel an action
        self.get_logger().info("Stopping initiated")
        self._stop_move()
        self.goal_handle = None
        return CancelResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        # Takes care of multiple goal requests
        if self.goal_handle_ != None:
            if self.goal_handle_.is_active:
                self.get_logger().info("Stopping the executing goal")
                self._stop_move()
                self.goal_handle_.canceled()

        self.goal_handle_ = goal_handle
        self.get_logger().info("Executing the new goal")
        self.goal_handle_.execute()

    def _finish_short_trajectory(self, goal_handle, points):
        # Too short to interpolate (single point, or < 2 samples of interpolate_sample_time):
        # see neobotix/elite-robots2#67. Never stream a lone far-away point - the arm would jump.
        result = FollowJointTrajectory.Result()
        self.goal_handle_ = None
        current = self.elite_robot.current_joint
        target = [math.degrees(p) for p in points[-1].positions[:6]] if points else current
        error = max(abs(t - c) for t, c in zip(target, current))
        if error < 0.1:
            goal_handle.succeed()
            result.error_code = result.SUCCESSFUL
            result.error_string = "Already at goal"
        else:
            goal_handle.abort()
            result.error_code = result.INVALID_GOAL
            result.error_string = f"Trajectory too short to execute ({error:.2f} deg from goal)"
        self.get_logger().warn(f"Short trajectory ({len(points)} points): {result.error_string}")
        return result

    def _abort(self, goal_handle, error_code, message, stop_robot=False):
        if stop_robot:
            self.elite_robot.TT_clear_buff()
            self.elite_robot.stop()
        goal_handle.abort()
        self.goal_handle_ = None
        result = FollowJointTrajectory.Result()
        result.error_code = error_code
        result.error_string = message
        self.get_logger().error(f"Trajectory aborted: {message}")
        return result

    def execute_callback(self, goal_handle):
        points = goal_handle.request.trajectory.points
        # Leaving REMOTE mode (e.g. jogging in TEACH) turns the servo off and it stays off when
        # switching back; the controller then rejects every streamed point.
        if self.elite_robot.servo_status is not True:
            return self._abort(goal_handle, FollowJointTrajectory.Result.INVALID_GOAL,
                               "Servo is off - switch the pendant to REMOTE and restart the driver")
        if len(points) < 2:
            return self._finish_short_trajectory(goal_handle, points)
        joints = []
        joint = []
        time_stamp = []
        for joint_index in range(6):
            sum_time, f, s, a = get_path_fun(points, joint_index)
            jointi = []
            length = int(sum_time/self.interpolate_sample_time)
            for point_index in range(length):
                jointi.append(math.degrees(
                    f(self.interpolate_sample_time*point_index)))
            joints.append(jointi)

        length = len(joints[0])
        if length < 2:
            return self._finish_short_trajectory(goal_handle, points)

        for point_index in range(length):
            time_stamp.append(point_index*self.interpolate_sample_time)
            for i in range(6):
                joint.append(joints[i][point_index])
            joint.append(0.0)
            joint.append(0.0)

        # SDK documents the sample time as an integer in ms (2~100)
        self.elite_robot.TT_init(t=int(round(time_stamp[1]*1000)))
        t_stream_start = time.monotonic()
        last_joint = []
        for i in range(len(time_stamp)):
            # check if cancellation is requested
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info("Returning stop from the execution")
                result = FollowJointTrajectory.Result()
                result.error_code = result.SUCCESSFUL
                result.error_string = "Cancelled"
                
                self.goal_handle_ = None
                self.elite_robot.TT_clear_buff()
                return result

            # Pace the stream in real time: the controller (V3.16) executes points as they
            # arrive instead of draining its buffer at the TT_init sample time, so pushing
            # all points at once plays the trajectory several times faster than commanded.
            delay = t_stream_start + time_stamp[i] - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            temp_joint = joint[i*8:i*8+6]
            # SDK returns True on success and a (False, message, id) tuple on error
            ret = self.elite_robot.TT_add_joint(temp_joint)
            if ret is not True:
                reason = ret[1] if isinstance(ret, tuple) else ret
                return self._abort(goal_handle, FollowJointTrajectory.Result.INVALID_GOAL,
                                   f"Controller rejected point {i}/{length}: {reason}", stop_robot=True)
            last_joint = temp_joint

        # Wait for arrival with a tolerance, a timeout and cancel support
        deadline = t_stream_start + time_stamp[-1] + 5.0
        while True:
            time.sleep(0.1)
            if goal_handle.is_cancel_requested:
                self.elite_robot.TT_clear_buff()
                self.elite_robot.stop()
                goal_handle.canceled()
                self.goal_handle_ = None
                self.get_logger().info("Returning stop from the execution")
                result = FollowJointTrajectory.Result()
                result.error_code = result.SUCCESSFUL
                result.error_string = "Cancelled"
                return result
            error = max(abs(c - g) for c, g in zip(self.elite_robot.current_joint, last_joint))
            if error < 0.1:
                self.elite_robot.TT_clear_buff()
                break
            if time.monotonic() > deadline:
                return self._abort(goal_handle, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                                   f"Did not reach goal within 5 s of trajectory end ({error:.2f} deg off)",
                                   stop_robot=True)

        goal_handle.succeed()

        # reset the global goal_handle
        self.goal_handle_ = None

        # ToDo: Handle errors and failures
        result = FollowJointTrajectory.Result()
        result.error_code = result.SUCCESSFUL
        result.error_string = "Completed"

        self.get_logger().info("FollowJointTrajectory Completed the Goal")

        return result

    def _stop_move(self) -> bool:
        request = StopMove.Request()
        self.future = self.stop_mov_cli.call_async(request)
        time.sleep(1)
        return True

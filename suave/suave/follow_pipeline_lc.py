# Copyright 2023 Gustavo Rezende Silva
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

"""Lifecycle node that follows a detected pipeline."""

from dataclasses import dataclass
from enum import Enum

import math
import threading
import time
from typing import Callable
from typing import Optional

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped

import rclpy
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import Node
from rclpy.lifecycle import State
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.timer import Rate

from std_msgs.msg import Bool
from std_msgs.msg import Float32

from suave.action_server_utils import accept_cancel
from suave.action_server_utils import make_goal_callback
from suave.action_server_utils import use_action_server
from suave.action_server_utils import wait_for_action_completion
from suave.current_speed_policy import optimal_pipeline_velocity
from suave.mavros_position_controller import MavrosPositionController
from suave.ros_service_utils import call_service_with_timeout

from suave_msgs.action import FollowPipeline
from suave_msgs.srv import GetPath


class _FollowStopReason(Enum):
    """Reasons why pipeline traversal can stop before completion."""

    CANCELED = 'canceled'
    TIMED_OUT = 'timed_out'
    LEGACY_ABORT = 'legacy_abort'
    DEACTIVATED = 'deactivated'


@dataclass
class _FollowTraversalResult:
    """Result returned by the shared pipeline traversal."""

    completed: bool
    stop_reason: Optional[_FollowStopReason]
    distance_inspected: float
    last_point: Optional[PoseStamped]


class PipelineFollowerLC(Node):
    """Lifecycle node that follows a detected pipeline path."""

    def __init__(self, node_name, **kwargs):
        """Create the pipeline follower node."""
        super().__init__(node_name, **kwargs)
        self.abort_follow = False
        self._action_server = None
        self._abort_event = threading.Event()
        self._goal_executing = threading.Event()
        self._position_callback_group = MutuallyExclusiveCallbackGroup()
        self._path_callback_group = MutuallyExclusiveCallbackGroup()
        self._current_callback_group = MutuallyExclusiveCallbackGroup()
        self._controller = None
        self._current_diagnostics_sub = None
        self._current_measurement = None
        self._inspection_origin = None
        self._warned_speed_config = False
        self._warned_stale_current = False
        self.get_path_timer = None
        self.get_path_service = None
        self.pipeline_inspected_pub = None
        self.pipeline_distance_inspected_pub = None
        self.declare_parameter('ground_depth_gz', -20.0)
        self.declare_parameter('altitude', 1.25)
        self.declare_parameter('current_aware_path', False)
        self.declare_parameter('current_aware_speed', False)
        self.declare_parameter('current_speed_mps', 0.0)
        self.declare_parameter('current_direction', 0.0)
        self.declare_parameter('current_speed_limit_mps', 1.0)
        self.declare_parameter('current_measurement_timeout', 2.5)
        self.declare_parameter('pipeline_cruise_water_speed', 0.3)
        self.declare_parameter('pipeline_min_ground_speed', 0.05)
        self.declare_parameter('pipeline_max_ground_speed', 0.75)
        self.declare_parameter('pipeline_cross_track_gain', 0.5)
        self.declare_parameter('pipeline_max_cross_track_speed', 0.3)
        self.declare_parameter('pipeline_max_deceleration', 0.2)
        self.declare_parameter('pipeline_velocity_update_rate', 2.0)
        self.declare_parameter('pipeline_current_control_timeout', 12.0)
        self.declare_parameter('altitude_velocity_gain', 0.5)
        self.declare_parameter('max_vertical_speed', 0.2)
        self.declare_parameter('system_mode_marker', '__DEFAULT__')
        self.declare_parameter('use_action_server', False)
        self.trigger_configure()

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Create configured publishers, clients, and the action server."""
        self.get_logger().info('on_configure() is called.')

        self.pipe_path = []
        self.first_inspection = True
        self.distance_inspected = 0.0
        self.last_point = None

        self.get_path_timer = self.create_rate(5)
        self.get_path_service = self.create_client(
            GetPath,
            'pipeline/get_path',
            callback_group=self._path_callback_group)

        self.pipeline_inspected_pub = self.create_lifecycle_publisher(
            Bool, 'pipeline/inspected', 10)

        self.pipeline_distance_inspected_pub = self.create_publisher(
            Float32, 'pipeline/distance_inspected', 10)

        ground_depth = self.get_parameter(
            'ground_depth_gz').get_parameter_value().double_value
        self._controller = MavrosPositionController(
            self,
            ground_depth,
            self._position_callback_group,
        )
        self._current_measurement = None
        self._current_diagnostics_sub = self.create_subscription(
            DiagnosticArray,
            '/diagnostics',
            self._current_diagnostics_cb,
            10,
            callback_group=self._current_callback_group,
        )

        self._action_server = ActionServer(
            self,
            FollowPipeline,
            'follow_pipeline',
            execute_callback=self._execute_follow_pipeline,
            goal_callback=make_goal_callback(self),
            cancel_callback=accept_cancel,
        )

        self.get_logger().info('on_configure() completed')
        return TransitionCallbackReturn.SUCCESS

    def _current_diagnostics_cb(self, message: DiagnosticArray) -> None:
        """Store the latest complete and valid ocean-current measurement."""
        for status in message.status:
            if status.message != 'QA status':
                continue
            values = {value.key: value.value for value in status.values}
            speed_mps = values.get(
                'current_speed_mps', values.get('ocean_current_speed_mps'))
            direction = values.get(
                'current_direction', values.get('ocean_current_direction'))
            if speed_mps is None or direction is None:
                continue
            try:
                speed_mps = float(speed_mps)
                direction = float(direction)
            except ValueError:
                self.get_logger().warning(
                    'Ignoring invalid ocean-current diagnostic')
                continue
            if (
                    not math.isfinite(speed_mps) or speed_mps < 0.0 or
                    not math.isfinite(direction)):
                self.get_logger().warning(
                    'Ignoring out-of-range ocean-current diagnostic')
                continue
            speed_limit = self.get_parameter(
                'current_speed_limit_mps').value
            if speed_mps > speed_limit:
                self.get_logger().warning(
                    'Ignoring ocean-current speed above configured limit')
                continue

            self._current_measurement = (
                speed_mps, direction % 360.0, time.monotonic())
            self._warned_stale_current = False
            return

    def _current_speed_enabled(self) -> bool:
        """Return whether fresh, bounded current-aware speed control is enabled."""
        if not self.get_parameter('current_aware_speed').value:
            return False
        config = (
            self.get_parameter('current_measurement_timeout').value > 0.0,
            math.isfinite(self.get_parameter(
                'current_speed_limit_mps').value),
            self.get_parameter('current_speed_limit_mps').value > 0.0,
            self.get_parameter('pipeline_cruise_water_speed').value > 0.0,
            self.get_parameter('pipeline_min_ground_speed').value >= 0.0,
            self.get_parameter('pipeline_max_ground_speed').value >
            self.get_parameter('pipeline_min_ground_speed').value,
            self.get_parameter('pipeline_cross_track_gain').value >= 0.0,
            self.get_parameter('pipeline_max_cross_track_speed').value >= 0.0,
            self.get_parameter('pipeline_max_deceleration').value > 0.0,
            self.get_parameter('pipeline_velocity_update_rate').value > 0.0,
            self.get_parameter('altitude_velocity_gain').value >= 0.0,
            self.get_parameter('max_vertical_speed').value > 0.0,
        )
        if not all(config):
            if not self._warned_speed_config:
                self.get_logger().error(
                    'Invalid current-aware speed parameters; using '
                    'position setpoints')
                self._warned_speed_config = True
            return False
        return self._fresh_current_measurement() is not None

    def _fresh_current_measurement(self):
        """Return the latest physical current speed if its data is still fresh."""
        measurement = self._current_measurement
        if measurement is None:
            return None
        speed_mps, direction, received_at = measurement
        timeout = self.get_parameter('current_measurement_timeout').value
        if time.monotonic() - received_at > timeout:
            return None
        return speed_mps, direction

    def _make_pipeline_setpoint(self, gz_pose: Pose) -> PoseStamped:
        """Create the local-frame inspection target without publishing it."""
        setpoint = PoseStamped()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.header.frame_id = 'map'
        setpoint.pose.position.x = gz_pose.position.x
        setpoint.pose.position.y = gz_pose.position.y
        setpoint.pose.position.z = (
            self.get_parameter('ground_depth_gz').value +
            self.get_parameter('altitude').value)
        setpoint.pose.orientation.w = 1.0
        return setpoint

    def _follow_current_aware_waypoint(
            self, gz_pose: Pose, start_position,
            setpoint: PoseStamped, rate: Rate,
            should_stop: Callable[[], Optional[_FollowStopReason]]
            ) -> tuple[
                Optional[PoseStamped], Optional[_FollowStopReason]]:
        """Follow one waypoint using current-aware, bounded velocity targets."""
        if self._controller is None:
            return None, None

        control_started = time.monotonic()
        control_timeout = self.get_parameter(
            'pipeline_current_control_timeout').value
        try:
            while True:
                stop_reason = should_stop()
                if stop_reason is not None:
                    return setpoint, stop_reason

                if self._controller.is_xy_setpoint_reached(setpoint, 0.5):
                    return setpoint, None

                if (
                        control_timeout > 0.0 and
                        time.monotonic() - control_started >= control_timeout):
                    self.get_logger().warning(
                        'Current-aware waypoint control timed out; falling '
                        'back to position setpoints')
                    return None, None

                current = self._fresh_current_measurement()
                if current is None:
                    if not self._warned_stale_current:
                        self.get_logger().warning(
                            'Ocean-current measurement is stale; falling '
                            'back to position setpoints')
                        self._warned_stale_current = True
                    return None, None

                local_pose = self._controller.local_pose
                if local_pose is None:
                    self._controller.publish_velocity(0.0, 0.0)
                    rate.sleep()
                    continue
                if start_position is None:
                    start_position = local_pose.pose.position

                current_speed, current_direction = current
                remaining_distance = math.hypot(
                    setpoint.pose.position.x -
                    local_pose.pose.position.x,
                    setpoint.pose.position.y -
                    local_pose.pose.position.y)
                vx, vy = optimal_pipeline_velocity(
                    start_position,
                    gz_pose.position,
                    local_pose.pose.position,
                    current_speed,
                    current_direction,
                    self.get_parameter(
                        'pipeline_cruise_water_speed').value,
                    self.get_parameter(
                        'pipeline_min_ground_speed').value,
                    self.get_parameter(
                        'pipeline_max_ground_speed').value,
                    self.get_parameter(
                        'pipeline_cross_track_gain').value,
                    self.get_parameter(
                        'pipeline_max_cross_track_speed').value,
                    remaining_distance,
                    self.get_parameter(
                        'pipeline_max_deceleration').value,
                )
                target_z = setpoint.pose.position.z
                vz = self.get_parameter('altitude_velocity_gain').value * (
                    target_z - local_pose.pose.position.z)
                max_vertical_speed = self.get_parameter(
                    'max_vertical_speed').value
                vz = max(-max_vertical_speed, min(vz, max_vertical_speed))
                self._controller.publish_velocity(vx, vy, vz)
                rate.sleep()
        finally:
            self._controller.publish_velocity(0.0, 0.0)

    def _make_result(
            self, success: bool, distance_inspected: float = 0.0,
            timed_out: bool = False) -> FollowPipeline.Result:
        """Create a FollowPipeline action result."""
        result = FollowPipeline.Result()
        result.distance_inspected = distance_inspected
        result.success = success
        result.timed_out = timed_out
        return result

    def _load_pipe_path_once(self) -> bool:
        """Load and store the pipeline path when it has not been loaded yet."""
        if not self.first_inspection:
            return True
        request = GetPath.Request()
        request.use_current_aware_path = self.get_parameter(
            'current_aware_path').get_parameter_value().bool_value
        request.current_speed_mps = self.get_parameter(
            'current_speed_mps').get_parameter_value().double_value
        request.current_direction = self.get_parameter(
            'current_direction').get_parameter_value().double_value
        response = call_service_with_timeout(
            self, self.get_path_service, request)
        if response is None:
            return False
        self.pipe_path = list(response.path.poses)
        self.distance_inspected = 0.0
        self.last_point = None
        self._inspection_origin = None
        if self._controller is not None:
            local_pose = self._controller.local_pose
            if local_pose is not None:
                self._inspection_origin = local_pose.pose.position
        self.first_inspection = False
        return True

    def _get_pipeline_setpoint(
            self, gz_pose: Pose) -> Optional[PoseStamped]:
        """Request a fixed-altitude setpoint for a pipeline pose."""
        if self._controller is None:
            return None
        altitude = self.get_parameter(
            'altitude').get_parameter_value().double_value
        return self._controller.publish_gazebo_setpoint(
            gz_pose, altitude)

    def _wait_for_setpoint(
            self, gz_pose: Pose, rate: Rate,
            should_stop: Callable[[], Optional[_FollowStopReason]]
            ) -> tuple[Optional[PoseStamped], Optional[_FollowStopReason]]:
        """Wait for a setpoint or return the requested stop reason."""
        while True:
            stop_reason = should_stop()
            if stop_reason is not None:
                return None, stop_reason
            setpoint = self._get_pipeline_setpoint(gz_pose)
            if setpoint is not None:
                return setpoint, None
            rate.sleep()

    def _wait_until_setpoint_reached(
            self, gz_pose: Pose, setpoint: PoseStamped, rate: Rate,
            should_stop: Callable[[], Optional[_FollowStopReason]]
            ) -> tuple[Optional[PoseStamped], Optional[_FollowStopReason]]:
        """Wait until a setpoint is reached or a stop is requested."""
        if self._controller is None:
            return None, None
        count = 0
        while not self._controller.is_xy_setpoint_reached(setpoint, 0.5):
            stop_reason = should_stop()
            if stop_reason is not None:
                return setpoint, stop_reason
            if count > 10:
                setpoint_returned, stop_reason = self._wait_for_setpoint(
                    gz_pose, rate, should_stop)
                if setpoint_returned is None:
                    return None, stop_reason
                setpoint = setpoint_returned
                if stop_reason is not None:
                    return setpoint, stop_reason
            count += 1
            rate.sleep()
        return setpoint, None

    def _publish_distance_progress(self, distance_inspected: float) -> None:
        """Publish the current inspected pipeline distance."""
        distance_message = Float32()
        distance_message.data = distance_inspected
        self.pipeline_distance_inspected_pub.publish(distance_message)

    def _publish_pipeline_inspected(self) -> None:
        """Publish that the complete pipeline path was inspected."""
        inspected_message = Bool()
        inspected_message.data = True
        self.pipeline_inspected_pub.publish(inspected_message)

    def _follow_pipeline_path(
            self,
            should_stop: Callable[[], Optional[_FollowStopReason]],
            on_progress: Optional[
                Callable[[float, PoseStamped], None]] = None,
            ) -> _FollowTraversalResult:
        """Continue the path while retaining mission-wide inspection progress."""
        legacy_rate = self.create_rate(0.5)
        current_rate = None

        if self._inspection_origin is None and self._controller is not None:
            local_pose = self._controller.local_pose
            if local_pose is not None:
                self._inspection_origin = local_pose.pose.position

        try:
            while self.pipe_path:
                stop_reason = should_stop()
                if stop_reason is not None:
                    return _FollowTraversalResult(
                        False, stop_reason,
                        self.distance_inspected, self.last_point)

                gz_pose = self.pipe_path[0]
                if self._current_speed_enabled():
                    if current_rate is None:
                        current_rate = self.create_rate(
                            self.get_parameter(
                                'pipeline_velocity_update_rate').value)
                    setpoint = self._make_pipeline_setpoint(gz_pose)
                    start_position = (
                        self.last_point.pose.position
                        if self.last_point is not None else None)
                    setpoint, stop_reason = \
                        self._follow_current_aware_waypoint(
                            gz_pose, start_position, setpoint,
                            current_rate, should_stop)
                    if setpoint is None and stop_reason is None:
                        setpoint, stop_reason = self._wait_for_setpoint(
                            gz_pose, legacy_rate, should_stop)
                        if stop_reason is None:
                            setpoint, stop_reason = \
                                self._wait_until_setpoint_reached(
                                    gz_pose, setpoint, legacy_rate,
                                    should_stop)
                else:
                    setpoint, stop_reason = self._wait_for_setpoint(
                        gz_pose, legacy_rate, should_stop)
                    if stop_reason is None:
                        setpoint, stop_reason = \
                            self._wait_until_setpoint_reached(
                                gz_pose, setpoint, legacy_rate,
                                should_stop)

                if stop_reason is None:
                    stop_reason = should_stop()
                if stop_reason is not None:
                    return _FollowTraversalResult(
                        False, stop_reason,
                        self.distance_inspected, self.last_point)

                self.pipe_path.pop(0)
                previous_point = self.last_point
                self.last_point = setpoint
                progress_origin = previous_point
                if progress_origin is None:
                    progress_origin = (
                        self._inspection_origin
                        if self._inspection_origin is not None else None)
                if progress_origin is not None and setpoint is not None:
                    progress_point = PoseStamped()
                    if isinstance(progress_origin, PoseStamped):
                        progress_point = progress_origin
                    else:
                        progress_point.pose.position.x = progress_origin.x
                        progress_point.pose.position.y = progress_origin.y
                        progress_point.pose.position.z = progress_origin.z
                    self.distance_inspected += self.calc_distance(
                        progress_point, setpoint)
                    self._publish_distance_progress(self.distance_inspected)
                    if on_progress is not None:
                        on_progress(self.distance_inspected, setpoint)
        finally:
            if current_rate is not None:
                self.destroy_rate(current_rate)

        self._publish_pipeline_inspected()
        self.get_logger().info('Follow pipeline completed')
        return _FollowTraversalResult(
            True, None, self.distance_inspected, self.last_point)

    def _execute_follow_pipeline(
            self, goal_handle: ServerGoalHandle) -> FollowPipeline.Result:
        """Follow the path with timeout, feedback, and cancellation support."""
        self._goal_executing.set()
        try:
            timeout = goal_handle.request.timeout
            start_time = time.time()

            if not self.get_path_service.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    'pipeline/get_path service not available')
                result = self._make_result(False, self.distance_inspected)
                goal_handle.abort()
                return result

            if not self._load_pipe_path_once():
                result = self._make_result(False, self.distance_inspected)
                goal_handle.abort()
                return result

            def should_stop() -> Optional[_FollowStopReason]:
                """Return the current action stop reason, if any."""
                if self._abort_event.is_set():
                    return _FollowStopReason.DEACTIVATED
                elapsed = time.time() - start_time
                if timeout > 0.0 and elapsed >= timeout:
                    return _FollowStopReason.TIMED_OUT
                if goal_handle.is_cancel_requested:
                    return _FollowStopReason.CANCELED
                return None

            def publish_feedback(
                    distance_inspected: float, setpoint: PoseStamped) -> None:
                """Publish action feedback for traversal progress."""
                feedback = FollowPipeline.Feedback()
                feedback.distance_inspected = distance_inspected
                goal_handle.publish_feedback(feedback)

            traversal = self._follow_pipeline_path(
                should_stop, on_progress=publish_feedback)
            if traversal.completed:
                goal_handle.succeed()
                return self._make_result(True, traversal.distance_inspected)
            if traversal.stop_reason is _FollowStopReason.TIMED_OUT:
                goal_handle.succeed()
                return self._make_result(
                    True, traversal.distance_inspected, timed_out=True)
            if traversal.stop_reason is _FollowStopReason.DEACTIVATED:
                goal_handle.abort()
                return self._make_result(False, traversal.distance_inspected)

            goal_handle.canceled()
            return self._make_result(False, traversal.distance_inspected)
        finally:
            self._goal_executing.clear()

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Start pipeline following unless action server mode is on."""
        self.get_logger().info('on_activate() is called.')
        legacy_mode = not use_action_server(self)
        if legacy_mode and self.executor is None:
            self.get_logger().error('Executor is None')
            return TransitionCallbackReturn.FAILURE

        result = super().on_activate(state)
        if result != TransitionCallbackReturn.SUCCESS:
            return result
        if legacy_mode:
            previous_task = getattr(self, 'follow_task', None)
            self.follow_task = self.executor.create_task(
                lambda: self._resume_legacy_follow(previous_task))
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Deactivate the node and stop pipeline following."""
        self.get_logger().info('on_deactivate() is called.')
        self._stop_following(wait=False)
        return super().on_deactivate(state)

    def _stop_following(self, wait=True) -> None:
        """Request a stop and optionally wait before reusing its resources."""
        self._abort_event.set()
        self.abort_follow = True
        if hasattr(self, 'follow_task') and self.follow_task is not None:
            self.follow_task.cancel()
            # Canceling an rclpy Task does not stop its running function.
            while wait and self.follow_task.executing():
                time.sleep(0.01)
        if wait:
            wait_for_action_completion(self)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Clean up the node."""
        self.get_logger().info('on_cleanup() is called.')
        self._stop_following()
        self._destroy_configured_entities()
        return TransitionCallbackReturn.SUCCESS

    def _destroy_configured_entities(self) -> None:
        """Destroy entities owned by the configured lifecycle state."""
        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None
        if self._controller is not None:
            self._controller.destroy()
            self._controller = None
        if self.get_path_service is not None:
            self.destroy_client(self.get_path_service)
            self.get_path_service = None
        if self._current_diagnostics_sub is not None:
            self.destroy_subscription(self._current_diagnostics_sub)
            self._current_diagnostics_sub = None
        if self.pipeline_inspected_pub is not None:
            self.destroy_lifecycle_publisher(self.pipeline_inspected_pub)
            self.pipeline_inspected_pub = None
        if self.pipeline_distance_inspected_pub is not None:
            self.destroy_publisher(self.pipeline_distance_inspected_pub)
            self.pipeline_distance_inspected_pub = None
        if self.get_path_timer is not None:
            self.destroy_rate(self.get_path_timer)
            self.get_path_timer = None

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Shut down the node."""
        self.get_logger().info('on_shutdown() is called.')
        self._stop_following()
        self._destroy_configured_entities()
        return TransitionCallbackReturn.SUCCESS

    def follow_pipeline(self) -> None:
        """Follow the pipeline path (legacy lifecycle-activation mode)."""
        self.get_logger().info('Follow pipeline started')

        def should_stop() -> Optional[_FollowStopReason]:
            """Stop traversal when lifecycle deactivation requests it."""
            if self.abort_follow:
                return _FollowStopReason.LEGACY_ABORT
            return None

        self._follow_pipeline_path(should_stop)

    def _run_legacy_follow(self) -> None:
        """Load the path and start following outside the lifecycle callback."""
        if not self._load_pipe_path_once():
            return
        self.follow_pipeline()

    def _resume_legacy_follow(self, previous_task) -> None:
        """Wait for an interrupted traversal, then resume in executor context."""
        while previous_task is not None and previous_task.executing():
            time.sleep(0.01)
        self.abort_follow = False
        self._abort_event.clear()
        self._run_legacy_follow()

    def calc_distance(
            self, pose1: PoseStamped, pose2: PoseStamped) -> float:
        """Return Euclidean XY distance between two stamped poses."""
        return math.sqrt(
            (pose1.pose.position.x - pose2.pose.position.x)**2 +
            (pose1.pose.position.y - pose2.pose.position.y)**2)


def main():
    """Run the pipeline follower lifecycle node."""
    rclpy.init()

    executor = rclpy.executors.MultiThreadedExecutor()
    lc_node = PipelineFollowerLC('f_follow_pipeline_node')
    executor.add_node(lc_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        lc_node.destroy_node()


if __name__ == '__main__':
    main()

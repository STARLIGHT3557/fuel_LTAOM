#!/usr/bin/env python3
"""Exercise mission admission, battery return, and bridge batch isolation."""
import copy
import math
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import SetMode, SetModeResponse
from nav_msgs.msg import Odometry, Path
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs import point_cloud2
from sensor_msgs.msg import BatteryState, PointCloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from uav_controller.msg import FlightStatus, TrajectorySetpoint
from uav_mission_msgs.msg import (MissionCommand, MissionStatus, TaskContext, PlannerStatus,
                                  TrajectoryStatus)
from visualization_msgs.msg import Marker


class BridgeTest(unittest.TestCase):
    def wait_for(self, predicate, timeout=3.0, message='condition not reached'):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.02)
        self.fail(message)

    def test_contract(self):
        clouds, hits, poses, commands, triggers, bounds, statuses = ([] for _ in range(7))
        reports, missions = [], []
        subscribers = [
            rospy.Subscriber('/fuel/planner_status', PlannerStatus, reports.append),
            rospy.Subscriber('/fuel/mission_command', MissionCommand, missions.append),
            rospy.Subscriber('/fuel/cloud_world', PointCloud2, clouds.append),
            rospy.Subscriber('/fuel/cloud_hits_world', PointCloud2, hits.append),
            rospy.Subscriber('/fuel/sensor_pose', PoseStamped, poses.append),
            rospy.Subscriber('/fuel/command', TrajectorySetpoint, commands.append),
            rospy.Subscriber('/fuel/trigger', Path, triggers.append),
            rospy.Subscriber('/fuel/exploration_bounds', Marker, bounds.append),
            rospy.Subscriber('/fuel/mission_status', MissionStatus, statuses.append),
        ]
        cloud_pub = rospy.Publisher('/fuel/cloud', PointCloud2, queue_size=2)
        odom_pub = rospy.Publisher('/fuel/odom', Odometry, queue_size=2)
        state_pub = rospy.Publisher('/fuel/control_state', FlightStatus, queue_size=2)
        battery_pub = rospy.Publisher('/fuel/battery', BatteryState, queue_size=2)
        cmd_pub = rospy.Publisher('/fuel/position_cmd', PositionCommand, queue_size=2)
        trajectory_pub = rospy.Publisher('/fuel/trajectory_status', TrajectoryStatus, queue_size=2)
        planner_pub = rospy.Publisher('/fuel/planner_status', PlannerStatus, queue_size=2)
        goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        mission_pub = rospy.Publisher('/fuel/mission_command', MissionCommand, queue_size=2)
        for service in ('/fuel/start', '/fuel/stop', '/fuel/return_home'):
            rospy.wait_for_service(service, timeout=10)
        start = rospy.ServiceProxy('/fuel/start', Trigger)
        stop = rospy.ServiceProxy('/fuel/stop', Trigger)
        return_home = rospy.ServiceProxy('/fuel/return_home', Trigger)
        self.assertFalse(start().success)

        def feed(ready=True, frame='lidar_link', x=2.0, y=3.0, z=1.5,
                 vx=0.0, battery=0.31, yaw=math.pi/2, yaw_rate=0.0, settled=False, points=None,
                 phase='HOLD', landing_cmd=None, grounded=False):
            stamp = rospy.Time.now()
            odom = Odometry(header=Header(stamp=stamp, frame_id='world'))
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.position.z = z
            odom.twist.twist.linear.x = vx
            odom.twist.twist.angular.z = yaw_rate
            odom.pose.pose.orientation.z = math.sin(yaw/2)
            odom.pose.pose.orientation.w = math.cos(yaw/2)
            state = FlightStatus(feedback_ready=ready,
                                 output_policy='CLOSED_LOOP' if ready else 'NO_OUTPUT',
                                 phase=phase if ready else 'WAIT')
            if landing_cmd:
                state.context = landing_cmd.context
                state.trajectory_id = landing_cmd.trajectory_id
                if grounded and landing_cmd.finished:
                    state.output_policy = 'ZERO_THRUST'
            charge = BatteryState(header=Header(stamp=stamp), percentage=battery)
            cloud = point_cloud2.create_cloud_xyz32(
                Header(stamp=stamp, frame_id=frame),
                points or [(1, 0, 0), (40, 0, 0), (0, 0, 0), (float('nan'), 1, 1)])
            if settled:
                planner_pub.publish(PlannerStatus(header=Header(stamp=stamp), context=returning,
                                    trajectory_id=1, state=PlannerStatus.GOAL_REACHED))
            odom_pub.publish(odom)
            state_pub.publish(state)
            battery_pub.publish(charge)
            cloud_pub.publish(cloud)
            time.sleep(0.03)

        for _ in range(5):
            feed(frame='unrelated_sensor_frame')
        self.assertFalse(clouds, 'Unexpected sensor frames must be rejected')
        for _ in range(15):
            feed()
        self.assertTrue(clouds and poses and bounds)
        self.assertEqual(len(bounds[-1].points), 24)
        points = list(point_cloud2.read_points(clouds[-1], field_names=('x', 'y', 'z')))
        self.assertEqual(len(points), 2, 'Keep all valid measured returns')
        self.assertEqual(hits[-1].width, 2, 'Every measured return remains visible')
        for actual, expected in zip(points[0], (2, 4.0865176032, 1.4340708282)):
            self.assertAlmostEqual(actual, expected, places=4)
        self.assertEqual(clouds[-1].header.stamp, poses[-1].header.stamp)

        cmd = PositionCommand()
        cmd.header.frame_id = 'world'
        cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        cmd.trajectory_id = 1
        cmd.position.x, cmd.position.y, cmd.position.z = 2, 3, 1.5
        cmd.velocity.x, cmd.acceleration.y, cmd.yaw = 0.2, 0.1, 0.7
        cmd.header.stamp = rospy.Time.now()
        cmd_pub.publish(cmd)
        time.sleep(0.05)
        self.assertFalse(commands, 'Commands must be gated before a task is authorized')

        self.assertTrue(start().success)
        self.wait_for(lambda: statuses and statuses[-1].state == MissionStatus.EXPLORING,
                      message='manager did not enter EXPLORING')
        explore = copy.deepcopy(statuses[-1].context)
        self.assertEqual(explore.task_type, TaskContext.EXPLORE)
        self.assertFalse(start().success, 'Duplicate start must not replace an active task')

        cmd.context = explore
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and not any(not item.finished for item in commands):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
            time.sleep(0.02)
        self.wait_for(lambda: any(not item.finished for item in commands),
                      message='authorized PositionCommand did not reach controller')
        moves = [item for item in commands if not item.finished]
        self.assertEqual(moves[-1].context, explore)
        self.assertEqual(moves[-1].trajectory_id, 1)
        self.assertAlmostEqual(moves[-1].velocity.x, 0.2, places=5)
        self.assertAlmostEqual(moves[-1].acceleration.y, 0.1, places=5)

        # During exploration the map input is limited to the camera view.
        ahead_and_left = [(2, 0, 0), (0, 2, 0)]
        for _ in range(5):
            feed(points=ahead_and_left)
        points = list(point_cloud2.read_points(clouds[-1], field_names=('x', 'y', 'z')))
        self.assertEqual(len(points), 1, 'Only the camera view enters the exploration map')
        self.assertGreater(points[0][1], 4.0, 'The kept return lies ahead of the nose (+y)')

        # Repeated planning failures are diagnostic, not a return request.
        for count in (1, 2, 3, 4, 5, 6, 100):
            planner_pub.publish(PlannerStatus(header=Header(stamp=rospy.Time.now()),
                context=explore, state=PlannerStatus.FAILED, consecutive_failures=count))
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
            feed()
            self.assertEqual(statuses[-1].state, MissionStatus.EXPLORING)
            self.assertEqual(statuses[-1].context, explore)

        wrong = copy.deepcopy(explore)
        wrong.source_id = 'untrusted_planner'
        cmd.context = wrong
        cmd.trajectory_id = 2
        cmd.header.stamp = rospy.Time.now()
        cmd_pub.publish(cmd)
        time.sleep(0.08)
        self.assertFalse(any(item.context.source_id == 'untrusted_planner' for item in commands),
                         'Wrong-source command crossed the bridge')

        self.assertTrue(return_home().success)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                      message='manual return did not enter PREPARE_RETURN')
        returning = copy.deepcopy(statuses[-1].context)
        self.assertEqual(returning.task_type, TaskContext.RETURN_HOME)
        self.assertGreater(returning.mission_id, explore.mission_id)
        self.assertTrue(return_home().success)
        time.sleep(0.05)
        self.assertEqual(statuses[-1].context.mission_id, returning.mission_id)

        old_count = len([item for item in commands if not item.finished])
        cmd.context = explore
        cmd.trajectory_id = 99
        cmd.header.stamp = rospy.Time.now()
        cmd_pub.publish(cmd)
        time.sleep(0.08)
        self.assertEqual(old_count, len([item for item in commands if not item.finished]),
                         'Old exploration command entered the return task')

        cmd.context = returning
        cmd.trajectory_id = 1
        for _ in range(3):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == returning and not item.finished for item in commands),
                      message='return command did not cross the bridge')
        for _ in range(5):
            feed(points=ahead_and_left)
        points = list(point_cloud2.read_points(clouds[-1], field_names=('x', 'y', 'z')))
        self.assertEqual(len(points), 2, 'Return keeps 360-degree map input')
        deadline = time.monotonic() + 5.0
        while trajectory_pub.get_num_connections() == 0 and time.monotonic() < deadline:
            feed()
        self.assertGreater(trajectory_pub.get_num_connections(), 0)
        active = TrajectoryStatus(context=returning, trajectory_id=1, state=TrajectoryStatus.ACTIVE)
        for _ in range(3):
            active.header.stamp = rospy.Time.now()
            trajectory_pub.publish(active)
            feed()
        self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING,
                      message='executor activation did not enter RETURNING')
        for _ in range(12):
            feed(x=0.0, y=0.0, z=1.0, yaw=0.0)
        self.assertNotEqual(statuses[-1].state, MissionStatus.HOME_HOLD,
                            'Physical arrival must not bypass an unfinished reference')
        for _ in range(12):
            feed(x=0.0, y=0.0, z=1.0, settled=True)
        self.assertNotEqual(statuses[-1].state, MissionStatus.HOME_HOLD,
                            'Position alone must not complete return with nonzero yaw')
        for _ in range(12):
            feed(x=0.0, y=0.0, z=1.0, yaw=0.0, yaw_rate=0.5, settled=True)
        self.assertNotEqual(statuses[-1].state, MissionStatus.HOME_HOLD,
                            'Passing through zero yaw while rotating is not stable arrival')
        for _ in range(12):
            feed(x=0.0, y=0.0, z=1.0, yaw=0.0, settled=True)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.HOME_HOLD,
                      message='stable physical home did not produce HOME_HOLD')
        self.assertEqual(statuses[-1].return_reason, MissionStatus.MANUAL_RETURN)
        self.wait_for(lambda: commands and commands[-1].finished,
                      message='HOME_HOLD did not issue a finished home setpoint')
        self.assertAlmostEqual(commands[-1].position.z, 1.0)
        # Completion follows both terminal reference and actual yaw convergence.
        self.assertAlmostEqual(commands[-1].yaw, 0.0)
        self.assertFalse(statuses[-1].mission_done)

        fcu = rospy.Publisher('/mavros/state', State, queue_size=2)
        extended = rospy.Publisher('/mavros/extended_state', ExtendedState, queue_size=2)
        mode_requests = []

        def set_mode(req):
            mode_requests.append(req.custom_mode)
            return SetModeResponse(mode_sent=True)

        mode_server = rospy.Service('/mavros/set_mode', SetMode, set_mode)
        self.wait_for(lambda: fcu.get_num_connections())

        def landing_tick(z, mode='OFFBOARD', armed=True):
            now = rospy.Time.now()
            fcu.publish(State(header=Header(stamp=now), connected=True, armed=armed, mode=mode))
            feed(x=0, y=0, z=z, yaw=0, phase='HOLD')

        for _ in range(12):
            landing_tick(1.0)
        self.assertTrue(mode_requests)
        self.assertTrue(all(mode == 'AUTO.LAND' for mode in mode_requests))
        self.assertEqual(statuses[-1].state, MissionStatus.HOME_HOLD,
                         'service ACK was treated as actual mode change')
        self.assertTrue(commands[-1].finished)
        for _ in range(6):
            landing_tick(1.0, mode='AUTO.LAND')
        self.assertEqual(statuses[-1].state, MissionStatus.LANDING)
        for _ in range(12):
            landing_tick(0.0, mode='AUTO.LAND')
        self.assertFalse(statuses[-1].mission_done, 'zero height was treated as disarmed')
        for _ in range(6):
            landing_tick(0.0, mode='AUTO.LAND', armed=False)
        self.assertEqual(statuses[-1].state, MissionStatus.LANDED)
        self.assertTrue(statuses[-1].mission_done)

        self.assertTrue(stop().success)
        for _ in range(5):
            feed(battery=0.30)
        self.assertTrue(start().success, 'Exactly 30% must still permit exploration')
        self.wait_for(lambda: statuses[-1].state == MissionStatus.EXPLORING)
        low_battery_explore = statuses[-1].context.mission_id
        for _ in range(3):
            feed(battery=0.29)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                      message='31% to 29% did not trigger return')
        low_return = copy.deepcopy(statuses[-1].context)
        self.assertEqual(statuses[-1].return_reason, MissionStatus.LOW_BATTERY)
        self.assertGreater(low_return.mission_id, low_battery_explore)
        for _ in range(4):
            feed(battery=0.31)
        self.assertEqual(statuses[-1].context, low_return,
                         'Battery recovery must not cancel or recreate return')
        self.assertIn(statuses[-1].state, (MissionStatus.PREPARE_RETURN, MissionStatus.RETURNING))

        # A low-battery return uses the same landing path. RC takeover must
        # cancel it permanently, even if OFFBOARD and ground reports resume.
        returning = low_return
        active.context = returning
        for _ in range(20):
            now = rospy.Time.now()
            fcu.publish(State(header=Header(stamp=now), connected=True, armed=True, mode='OFFBOARD'))
            extended.publish(ExtendedState(header=Header(stamp=now),
                                           landed_state=ExtendedState.LANDED_STATE_IN_AIR))
            active.header.stamp = now
            trajectory_pub.publish(active)
            feed(x=0, y=0, z=1, yaw=0, settled=True)
        for _ in range(6):
            landing_tick(1.0, mode='AUTO.LAND')
        self.assertEqual(statuses[-1].state, MissionStatus.LANDING)
        requests_before_takeover = len(mode_requests)
        fcu.publish(State(header=Header(stamp=rospy.Time.now()), connected=True, armed=True, mode='POSCTL'))
        self.wait_for(lambda: statuses[-1].state == MissionStatus.LANDING_ABORTED)
        for _ in range(40):
            landing_tick(0.0)
        self.assertEqual(statuses[-1].state, MissionStatus.LANDING_ABORTED)
        self.assertEqual(len(mode_requests), requests_before_takeover,
                         'mode requested after operator takeover')
        mode_server.shutdown()

        # The box limits exploration only: a return from outside it must reach the controller.
        self.assertTrue(stop().success)
        for _ in range(5):
            feed(x=30.0)
        self.assertTrue(return_home().success)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                      message='return from outside the box did not start')
        outside = copy.deepcopy(statuses[-1].context)
        cmd.context = outside
        cmd.trajectory_id = 1
        cmd.position.x = 30.0
        for _ in range(5):
            feed(x=30.0)
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == outside and not item.finished for item in commands),
                      message='bridge dropped a return that started outside the exploration box')
        cmd.position.x = 2.0

        # A REPLAN must not discard a return START still waiting for the controller.
        self.assertTrue(stop().success)
        for _ in range(5):
            feed()
        self.assertTrue(start().success)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.EXPLORING)
        exploration = copy.deepcopy(statuses[-1].context)
        cmd.context = exploration
        cmd.trajectory_id = 1
        cmd.position.x = 6.0
        for _ in range(5):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(
            lambda: any(item.context == exploration and item.trajectory_id == 1
                        and not item.finished for item in commands),
            message='first exploration reference was incorrectly treated as a jump')
        for _ in range(3):
            feed(ready=False, battery=0.29)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                      message='low battery did not start return without the controller')
        waiting = copy.deepcopy(statuses[-1].context)
        mission_pub.publish(MissionCommand(header=Header(stamp=rospy.Time.now(), frame_id='world'),
                                           context=waiting, command=MissionCommand.REPLAN))
        time.sleep(0.1)
        cmd.context = waiting
        cmd.trajectory_id = 1
        for _ in range(5):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == waiting and not item.finished for item in commands),
                      message='REPLAN discarded a return START waiting for the controller')

        # A hovering controller would fly straight at a far reference, so it must not receive one.
        self.assertTrue(stop().success)
        for _ in range(5):
            feed()
        self.assertTrue(return_home().success)
        self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                      message='return did not start')
        task = copy.deepcopy(statuses[-1].context)
        cmd.context = task
        cmd.trajectory_id = 1
        cmd.position.x = 6.0
        for _ in range(5):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == task and item.state == PlannerStatus.OUTPUT_TIMEOUT
                                  for item in reports),
                      message='a refused reference was not reported')
        self.wait_for(lambda: any(item.context == task and item.command == MissionCommand.REPLAN
                                  for item in missions),
                      message='a refused reference did not lead to a replan request')
        self.assertFalse(any(item.context == task and not item.finished for item in commands),
                         'A reference 4 m from the aircraft reached the controller')

        # The replanned reference near the aircraft goes through.
        cmd.position.x = 2.0
        cmd.trajectory_id = 2
        for _ in range(5):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == task and item.trajectory_id == 2 and not item.finished
                                  for item in commands),
                      message='a reference near the aircraft was refused')

        # Back in HOLD mid-task the same protection applies, but not while following a trajectory.
        cmd.position.x = 6.0
        cmd.trajectory_id = 3
        for _ in range(3):
            feed()
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        time.sleep(0.05)
        self.assertFalse(any(item.context == task and item.trajectory_id == 3 for item in commands),
                         'A far reference reached a hovering controller mid-task')
        for _ in range(3):
            feed(phase='TRAJECTORY')
            cmd.header.stamp = rospy.Time.now()
            cmd_pub.publish(cmd)
        self.wait_for(lambda: any(item.context == task and item.trajectory_id == 3 and not item.finished
                                  for item in commands),
                      message='tracking error while following a trajectory was treated as a jump')
        cmd.position.x = 2.0

        self.assertTrue(stop().success)
        for _ in range(5):
            feed(ready=False)
        self.assertFalse(start().success, 'Invalid controller state must reject exploration')
        goal = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='world'))
        goal.pose.orientation.w = 1.0
        previous_id = statuses[-1].context.mission_id
        goal_pub.publish(goal)
        time.sleep(0.1)
        self.assertEqual(statuses[-1].context.mission_id, previous_id,
                         'RViz start must obey the same readiness checks')


if __name__ == '__main__':
    rospy.init_node('test_fuel_bridge')
    rostest.rosrun('fuel_bridge', 'fuel_bridge_contract', BridgeTest)

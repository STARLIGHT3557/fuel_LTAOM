#!/usr/bin/env python3
"""Mission watchdogs and executor-owned return activation/completion."""
import copy
import time
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from uav_controller.msg import FlightStatus
from uav_mission_msgs.msg import MissionCommand, MissionStatus, PlannerStatus, TrajectoryStatus

STABLE_TIME = 1.5  # exploration_timeouts.test

class ExplorationTimeoutsTest(unittest.TestCase):
    def wait_for(self, predicate, message, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail(message)

    def test_guards(self):
        statuses = []
        commands = []
        subscriber = rospy.Subscriber('/fuel/mission_status', MissionStatus, statuses.append)
        rospy.Subscriber('/fuel/mission_command', MissionCommand, commands.append)
        odom_pub = rospy.Publisher('/fuel/odom', Odometry, queue_size=2)
        state_pub = rospy.Publisher('/fuel/control_state', FlightStatus, queue_size=2)
        battery_pub = rospy.Publisher('/fuel/battery', BatteryState, queue_size=2)
        planner_pub = rospy.Publisher('/fuel/planner_status', PlannerStatus, queue_size=2)
        trajectory_pub = rospy.Publisher('/fuel/trajectory_status', TrajectoryStatus, queue_size=8)
        current = {'context': None, 'planner_state': None, 'battery': 0.8,
                   'control': ('HOLD', 'WAIT', 'AIRBORNE_ENTRY')}

        def feed(_):
            stamp = rospy.Time.now()
            odom = Odometry(header=Header(stamp=stamp, frame_id='world'))
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
            phase, previous, reason = current['control']
            state_pub.publish(FlightStatus(header=Header(stamp=stamp), feedback_ready=True,
                                           output_policy='CLOSED_LOOP', phase=phase,
                                           previous_phase=previous, transition_reason=reason))
            battery_pub.publish(BatteryState(header=Header(stamp=stamp), percentage=current['battery']))
            context, state = current['context'], current['planner_state']
            if context is not None and state is not None:
                planner_pub.publish(PlannerStatus(header=Header(stamp=stamp), context=context,
                                                  state=state, consecutive_failures=100))

        timer = rospy.Timer(rospy.Duration(0.03), feed)
        try:
            rospy.wait_for_service('/fuel/start', timeout=10)
            start = rospy.ServiceProxy('/fuel/start', Trigger)
            stop = rospy.ServiceProxy('/fuel/stop', Trigger)
            self.wait_for(lambda: statuses and statuses[-1].battery_valid and
                          planner_pub.get_num_connections(), 'manager not ready')

            def begin():
                current['planner_state'] = None
                current['context'] = None
                current['battery'] = 0.8
                self.assertTrue(stop().success)
                self.wait_for(lambda: statuses[-1].state == MissionStatus.READY, 'stop did not reset task')
                time.sleep(0.1)
                response = start()
                self.assertTrue(response.success, response.message)
                self.wait_for(lambda: statuses[-1].state == MissionStatus.EXPLORING, 'start failed')
                current['context'] = copy.deepcopy(statuses[-1].context)

            def returned(reason):
                self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                              'expected return guard did not fire')
                self.assertEqual(statuses[-1].return_reason, reason)

            def takeoff_and_hover():
                current['control'] = ('TAKEOFF', 'WAIT', 'TAKEOFF_STARTED')
                time.sleep(0.15)
                current['control'] = ('HOVER_BEFORE', 'TAKEOFF', 'TAKEOFF_COMPLETE')
                time.sleep(0.15)
                self.assertEqual(statuses[-1].state, MissionStatus.READY)

            completed = ('TRAJECTORY', 'HOVER_BEFORE', 'HOVER_COMPLETE')
            takeoff_and_hover()
            current['control'] = completed
            self.wait_for(lambda: statuses[-1].state == MissionStatus.EXPLORING,
                          'completed automatic takeoff did not start exploration')
            self.assertTrue(stop().success)
            time.sleep(0.2)
            self.assertEqual(statuses[-1].state, MissionStatus.READY,
                             'completion heartbeat restarted a stopped mission')

            takeoff_and_hover()
            self.assertTrue(stop().success)
            current['control'] = completed
            time.sleep(0.2)
            self.assertEqual(statuses[-1].state, MissionStatus.READY,
                             'stop during hover did not cancel automatic start')
            current['battery'] = 0.2
            takeoff_and_hover()
            current['control'] = completed
            time.sleep(0.2)
            self.assertEqual(statuses[-1].state, MissionStatus.READY,
                             'automatic start bypassed the battery check')
            current['control'] = ('HOLD', 'WAIT', 'AIRBORNE_ENTRY')

            begin()
            current['planner_state'] = PlannerStatus.FAILED
            time.sleep(0.3)
            self.assertEqual(statuses[-1].state, MissionStatus.EXPLORING,
                             'failure count unexpectedly requested return')
            returned(MissionStatus.EXPLORE_PLAN_TIMEOUT)

            begin()
            self.wait_for(lambda: trajectory_pub.get_num_connections(), 'executor topic not ready')
            def execution(identifier, state):
                trajectory_pub.publish(TrajectoryStatus(context=current['context'],
                    trajectory_id=identifier, state=state))
            execution(1, TrajectoryStatus.ACTIVE)
            current['planner_state'] = PlannerStatus.FAILED
            execution(1, TrajectoryStatus.COMPLETED)
            time.sleep(0.3)
            execution(2, TrajectoryStatus.ACTIVE)
            execution(1, TrajectoryStatus.COMPLETED)  # delayed old completion
            time.sleep(10.3)
            self.assertEqual(statuses[-1].state, MissionStatus.EXPLORING,
                             'failed replans interrupted a segment still executing')
            execution(2, TrajectoryStatus.COMPLETED)
            self.wait_for(lambda: statuses[-1].return_reason == MissionStatus.EXPLORE_PLAN_FAILED,
                          'exhausted segment and continuous failures did not trigger return', 12)

            begin()
            current['planner_state'] = PlannerStatus.TRAJECTORY_READY
            time.sleep(0.15)
            current['planner_state'] = None
            returned(MissionStatus.TRAJECTORY_TIMEOUT)

            begin()
            current['planner_state'] = PlannerStatus.OUTPUT_TIMEOUT
            checkpoint = len(commands)
            self.wait_for(
                lambda: any(c.context == current['context'] and c.command == MissionCommand.REPLAN
                            for c in commands[checkpoint:]),
                'exploration output timeout did not request a local replan')
            self.assertEqual(statuses[-1].state, MissionStatus.EXPLORING)

            begin()
            current['planner_state'] = PlannerStatus.EXPLORATION_DONE
            returned(MissionStatus.EXPLORATION_DONE)

            begin()
            current['battery'] = 0.29
            returned(MissionStatus.LOW_BATTERY)
        finally:
            timer.shutdown()
            subscriber.unregister()

    def test_return_activation_and_watchdogs(self):
        statuses, commands = [], []
        subscribers = [
            rospy.Subscriber('/fuel/mission_status', MissionStatus, statuses.append),
            rospy.Subscriber('/fuel/mission_command', MissionCommand, commands.append),
        ]
        odom_pub = rospy.Publisher('/fuel/odom', Odometry, queue_size=2)
        state_pub = rospy.Publisher('/fuel/control_state', FlightStatus, queue_size=2)
        planner_pub = rospy.Publisher('/fuel/planner_status', PlannerStatus, queue_size=10)
        trajectory_pub = rospy.Publisher('/fuel/trajectory_status', TrajectoryStatus, queue_size=2)
        current ={'context': None, 'planner_state': None, 'trajectory_id': 0, 'x': 0.0}

        def feed(_):
            stamp = rospy.Time.now()
            odom = Odometry(header=Header(stamp=stamp, frame_id='world'))
            odom.pose.pose.position.x = current['x']
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
            state_pub.publish(FlightStatus(header=Header(stamp=stamp), feedback_ready=True,
                                           output_policy='CLOSED_LOOP', phase='HOLD'))
            context, state = current['context'], current['planner_state']
            if context is not None and state is not None:
                planner_pub.publish(PlannerStatus(header=Header(stamp=stamp), context=context,
                    trajectory_id=current['trajectory_id'], state=state))

        timer = rospy.Timer(rospy.Duration(0.03), feed)
        try:
            rospy.wait_for_service('/fuel/return_home', timeout=10)
            stop = rospy.ServiceProxy('/fuel/stop', Trigger)
            return_home = rospy.ServiceProxy('/fuel/return_home', Trigger)
            self.wait_for(lambda: statuses and odom_pub.get_num_connections() and
                          state_pub.get_num_connections() and planner_pub.get_num_connections() and
                          trajectory_pub.get_num_connections(), 'manager not connected')
            time.sleep(0.15)

            def begin():
                current.update(context=None, planner_state=None, trajectory_id=0)
                self.assertTrue(stop().success)
                self.wait_for(lambda: statuses[-1].state == MissionStatus.READY, 'stop failed')
                response = return_home()
                self.assertTrue(response.success, response.message)
                self.wait_for(lambda: statuses[-1].state == MissionStatus.PREPARE_RETURN,
                              'return did not start')
                current['context'] = copy.deepcopy(statuses[-1].context)
                return current['context']

            def activate(identifier, context=None):
                trajectory_pub.publish(TrajectoryStatus(header=Header(stamp=rospy.Time.now()),
                    context=context or current['context'], trajectory_id=identifier,
                    state=TrajectoryStatus.ACTIVE))

            def replan_since(index):
                return any(c.context == current['context'] and c.command == MissionCommand.REPLAN
                           for c in commands[index:])

            context = begin()
            current['planner_state'] = PlannerStatus.GOAL_REACHED
            stale = copy.deepcopy(context)
            stale.mission_id += 1
            activate(1, stale)
            activate(0)
            time.sleep(0.3)
            self.assertEqual(statuses[-1].state, MissionStatus.PREPARE_RETURN,
                             'zero ID, stale task or unactivated GOAL_REACHED advanced return')
            current['planner_state'] = PlannerStatus.PLANNING
            first_attempt = len(commands)
            self.wait_for(lambda: replan_since(first_attempt),
                          'first activation timeout must request same-task recovery')
            self.assertEqual(statuses[-1].state, MissionStatus.RETURN_RECOVERY)

            current.update(planner_state=PlannerStatus.EXECUTING, trajectory_id=1)
            activate(1)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'ACTIVE ignored')
            checkpoint = len(commands)
            status_checkpoint = len(statuses)
            time.sleep(1.6)  # Longer than the 1.2 s initial planning deadline.
            self.assertFalse(replan_since(checkpoint), 'normal execution reused the initial deadline')
            self.assertTrue(all(s.state == MissionStatus.RETURNING for s in statuses[status_checkpoint:]))

            # Execution still needs a live planner, even after the first ACTIVE.
            current['planner_state'] = None
            self.wait_for(lambda: replan_since(checkpoint), 'planner heartbeat watchdog was removed')
            self.assertEqual(statuses[-1].state, MissionStatus.RETURN_RECOVERY)
            current.update(planner_state=PlannerStatus.EXECUTING, trajectory_id=2)
            activate(2)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'recovery ACTIVE ignored')
            checkpoint = len(commands)
            current['planner_state'] = PlannerStatus.OUTPUT_TIMEOUT
            self.wait_for(lambda: replan_since(checkpoint), 'output timeout recovery was removed')
            current.update(planner_state=PlannerStatus.EXECUTING, trajectory_id=3)
            time.sleep(0.1)  # Drain the preceding timeout status before activation.
            activate(3)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'output recovery failed')

            # Old activation/goal messages cannot roll back the executing ID.
            activate(2)
            current.update(planner_state=PlannerStatus.GOAL_REACHED, trajectory_id=2)
            time.sleep(0.5)
            self.assertNotEqual(statuses[-1].state, MissionStatus.HOME_HOLD,
                                'old terminal reference completed the active task')
            current['trajectory_id'] = 3
            self.wait_for(lambda: statuses[-1].state == MissionStatus.HOME_HOLD,
                          'matching ACTIVE/GOAL_REACHED and stable home did not complete')

            # An arrival withdrawn late in the stable time restarts all of it, even when the
            # withdrawal and the next confirmation fall between two manager timer ticks.
            context = begin()
            current.update(planner_state=PlannerStatus.EXECUTING, trajectory_id=1)
            activate(1)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'ACTIVE ignored')
            current['planner_state'] = PlannerStatus.GOAL_REACHED
            time.sleep(STABLE_TIME - 0.1)
            self.assertNotEqual(statuses[-1].state, MissionStatus.HOME_HOLD, 'stable time ended early')
            for state in (PlannerStatus.EXECUTING, PlannerStatus.GOAL_REACHED):
                planner_pub.publish(PlannerStatus(header=Header(stamp=rospy.Time.now()), context=context,
                                                  trajectory_id=1, state=state))
            confirmed = time.monotonic()
            self.wait_for(lambda: statuses[-1].state == MissionStatus.HOME_HOLD,
                          'confirmed home did not complete after the withdrawal')
            self.assertGreaterEqual(time.monotonic() - confirmed, STABLE_TIME - 0.1,
                                    'withdrawn arrival kept its earlier stable time')

            # A finished reference that left the aircraft elsewhere must be replanned, not awaited.
            begin()
            current.update(x=1.0, planner_state=PlannerStatus.EXECUTING, trajectory_id=1)
            activate(1)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'ACTIVE ignored')
            checkpoint = len(commands)
            current['planner_state'] = PlannerStatus.GOAL_REACHED
            self.wait_for(lambda: replan_since(checkpoint),
                          'finished reference away from home was not replanned', 7.0)
            self.assertEqual(statuses[-1].state, MissionStatus.RETURN_RECOVERY)
            current['x'] = 0.0

            # A new batch must re-enable the initial deadline.
            begin()
            current['planner_state'] = PlannerStatus.PLANNING
            checkpoint = len(commands)
            self.wait_for(lambda: replan_since(checkpoint), 'new task did not reset activation timeout')

            # ACTIVE without any planner heartbeat must not disable all watchdogs.
            begin()
            activate(1)
            self.wait_for(lambda: statuses[-1].state == MissionStatus.RETURNING, 'ACTIVE ignored')
            checkpoint = len(commands)
            self.wait_for(lambda: replan_since(checkpoint), 'missing first planner heartbeat was ignored')
        finally:
            timer.shutdown()
            for subscriber in subscribers:
                subscriber.unregister()


if __name__ == '__main__':
    rospy.init_node('test_exploration_timeouts')
    rostest.rosrun('fuel_bridge', 'exploration_timeouts', ExplorationTimeoutsTest)

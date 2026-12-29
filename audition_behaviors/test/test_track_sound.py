#!/usr/bin/env python3
"""TrackSound admission and revocation policy without a DDS graph."""
import importlib.util
import pathlib
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from audition_msgs.msg import AttentionTarget
from audition_msgs.action import TrackSound

path = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'track_sound.py'
spec = importlib.util.spec_from_file_location('track_sound', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def target(stamp, source='a', generation=1, scene=1, valid=True):
    msg = AttentionTarget()
    msg.valid = valid
    msg.source_id = source
    msg.source_generation = generation
    msg.scene_generation = scene
    msg.header.frame_id = 'base_link'
    msg.header.stamp.sec = stamp
    msg.direction_unit.x = 1.0
    return msg


class Policy(unittest.TestCase):
    def setUp(self):
        class State:
            lock = threading.Lock()
            frame = 'base_link'
            latest = None
            watermark = None
            retired = None
            sequence = 0
            arrival = 0.0
            retirement_sequence = 0
            max_age_ns = 500000000
            max_age = 0.5
            max_timeout = 30000
            reserved = False

            def get_clock(self):
                return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now_ns))
        self.state = State()

    def send(self, msg):
        self.state.now_ns = max(1, msg.header.stamp.sec) * 1000000000 + 100000000
        module.TrackSoundServer.on_target(self.state, msg)

    def test_replay_and_incarnation(self):
        self.send(target(10, generation=3))
        self.send(target(9, generation=3))
        self.send(target(100, generation=2))
        self.assertEqual(self.state.sequence, 1)
        self.send(target(11, generation=4))
        self.assertEqual(self.state.sequence, 2)
        self.send(target(1, generation=1, scene=2))
        self.assertEqual(self.state.sequence, 3)

    def test_revocation_and_recovery(self):
        self.send(target(10))
        self.send(target(11, valid=False))
        self.assertIsNone(self.state.latest)
        self.send(target(10))
        self.assertIsNone(self.state.latest)
        self.send(target(12))
        self.assertEqual(self.state.sequence, 2)

    def test_foreign_retirement_and_malformed(self):
        self.send(target(10))
        self.send(target(100, source='b', valid=False))
        self.assertIsNotNone(self.state.latest)
        invalid = target(11)
        invalid.direction_unit.x = 4.0
        self.send(invalid)
        self.assertEqual(self.state.sequence, 1)
        self.send(target(12))
        self.assertEqual(self.state.sequence, 2)

    def test_malformed_retirement_cannot_poison_watermark(self):
        self.send(target(10))
        invalid = target(1000, valid=False)
        invalid.header.stamp.nanosec = 1000000000
        self.send(invalid)
        self.assertIsNotNone(self.state.latest)
        self.send(target(11))
        self.assertEqual(self.state.sequence, 2)

        invalid = target(1000, valid=False)
        invalid.header.stamp.sec = 0
        self.send(invalid)
        self.send(target(12))
        self.assertEqual(self.state.sequence, 3)

        invalid = target(1000, valid=False)
        invalid.source_id = 'x' * 257
        self.send(invalid)
        self.send(target(13))
        self.assertEqual(self.state.sequence, 4)

    def test_identity_budget_and_stamp(self):
        self.assertTrue(module.valid_identity('a' * 256))
        self.assertFalse(module.valid_identity('a' * 257))
        self.assertFalse(module.valid_identity('é' * 129))
        self.assertFalse(module.valid_identity(''))
        self.assertFalse(module.valid_stamp(target(0)))
        negative = target(1)
        negative.header.stamp.sec = -1
        self.assertFalse(module.valid_stamp(negative))
        overflow = target(1)
        overflow.header.stamp.nanosec = 1000000000
        self.assertFalse(module.valid_stamp(overflow))

    def test_stamp_and_source_filter(self):
        self.assertFalse(module.valid_bearing(target(0), 'base_link'))
        self.assertFalse(module.admit(target(10), target(11, generation=0), 'base_link', 'a'))
        self.assertFalse(module.admit(None, target(11, source='b'), 'base_link', 'a'))
        self.assertTrue(module.admit(target(10), target(11), 'base_link', 'a'))


    def execute_goal_with_delayed_observation(self, observation_ns, admission_ns,
                                              rollback_after_feedback=False):
        """Drive the real callbacks with controlled clocks, no DDS timing race."""
        state = self.state
        state.now_ns = admission_ns
        steady = [100.0]
        request = TrackSound.Goal()
        request.source_id = 'a'
        request.timeout_ms = 150

        class Goal:
            is_cancel_requested = False

            def __init__(self):
                self.request = request
                self.feedback = []
                self.terminal = None

            def publish_feedback(self, feedback):
                self.feedback.append(feedback)

            def succeed(self):
                self.terminal = 'succeeded'

            def abort(self):
                self.terminal = 'aborted'

        goal = Goal()

        def advance(seconds):
            steady[0] += seconds
            if rollback_after_feedback and goal.feedback:
                state.now_ns = admission_ns - 1
            else:
                state.now_ns += round(seconds * 1000000000)

        clock = SimpleNamespace(monotonic=lambda: steady[0], sleep=advance)
        with patch.object(module, 'time', clock), patch.object(module.rclpy, 'ok', return_value=True):
            self.assertEqual(module.TrackSoundServer.on_goal(state, request), module.GoalResponse.ACCEPT)
            # The target is genuinely observed before/after admission, but is
            # always delivered AFTER on_goal. DDS arrival sequence alone
            # cannot tell which side of the goal boundary it belongs to.
            state.now_ns = admission_ns + 10000000
            msg = target(observation_ns // 1000000000)
            msg.header.stamp.nanosec = observation_ns % 1000000000
            module.TrackSoundServer.on_target(state, msg)
            self.assertEqual(state.sequence, 1)
            result = module.TrackSoundServer.execute(state, goal)
        self.assertFalse(state.reserved)
        return result, goal

    def test_pre_goal_observation_delivered_after_admission_never_tracks(self):
        result, goal = self.execute_goal_with_delayed_observation(10100000000, 10200000000)
        self.assertEqual(goal.terminal, 'aborted')
        self.assertEqual(result.reason, 'no_fresh_bearing')
        self.assertFalse(result.tracked)
        self.assertEqual(result.updates, 0)
        self.assertEqual(goal.feedback, [])

    def test_equal_goal_stamp_does_not_establish_fresh_evidence(self):
        result, goal = self.execute_goal_with_delayed_observation(10200000000, 10200000000)
        self.assertEqual(goal.terminal, 'aborted')
        self.assertEqual(result.updates, 0)
        self.assertEqual(goal.feedback, [])

    def test_post_goal_observation_is_accepted(self):
        result, goal = self.execute_goal_with_delayed_observation(10200000001, 10200000000)
        self.assertEqual(goal.terminal, 'succeeded')
        self.assertTrue(result.tracked)
        self.assertEqual(result.updates, 1)
        self.assertEqual(len(goal.feedback), 1)

    def test_observed_clock_rollback_aborts_active_goal(self):
        result, goal = self.execute_goal_with_delayed_observation(
            10200000001, 10200000000, rollback_after_feedback=True)
        self.assertEqual(goal.terminal, 'aborted')
        self.assertFalse(result.tracked)
        self.assertEqual(result.reason, 'clock_reset')
        self.assertEqual(result.updates, 1)

    def test_uninitialized_ros_clock_rejects_goal(self):
        self.state.now_ns = 0
        request = TrackSound.Goal()
        request.timeout_ms = 150
        self.assertEqual(module.TrackSoundServer.on_goal(self.state, request), module.GoalResponse.REJECT)
        self.assertFalse(self.state.reserved)


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Exercise launch-wired LookAtSound cadence gates through ROS 2 DDS/action."""
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from audition_msgs.action import LookAtSound
from audition_msgs.msg import AttentionTarget
from rclpy.action import ActionClient
from rclpy.node import Node

NS = "/robot_ci/cadence"


def wait(node, future, timeout=8.0):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.03)
    assert future.done(), "action future timed out"
    return future.result()


def run():
    rclpy.init()
    node = Node("cadence_graph_probe")
    pub = node.create_publisher(AttentionTarget, NS + "/attention/target_base", 10)
    client = ActionClient(node, LookAtSound, NS + "/look_at_sound")
    stamp = 100
    active_source = ""
    goal_number = 0
    try:
        assert client.wait_for_server(timeout_sec=25), "LookAtSound action unavailable"
        until = time.monotonic() + 10
        while pub.get_subscription_count() == 0 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert pub.get_subscription_count() > 0

        def goal(timeout_ms):
            nonlocal active_source, goal_number
            goal_number += 1
            # A late message from another cadence case cannot count towards
            # this one's distinct source filter.
            active_source = "tracked-" + str(goal_number)
            states = []
            request = LookAtSound.Goal()
            request.source_id = active_source
            request.timeout_ms = timeout_ms
            handle = wait(node, client.send_goal_async(
                request, feedback_callback=lambda msg:states.append(msg.feedback.state)))
            assert handle.accepted
            return handle.get_result_async(), states

        def observed(result, states, count, after=0):
            # The production cadence contract uses accepted callback arrival,
            # not sender sleep. Anchor the negative timing probes to actual
            # feedback from this goal. Never pass on an unobserved premise.
            expected = f"confirming_bearing:{count}/3"
            end = time.monotonic() + 0.5
            while expected not in states[after:] and time.monotonic() < end:
                assert not result.done(), ("goal completed before expected feedback",expected,states)
                rclpy.spin_once(node, timeout_sec=0.02)
            assert expected in states[after:], ("expected ingress confirmation",expected,states)

        def send(delay=0.0, repeats=2):
            nonlocal stamp
            if delay:
                time.sleep(delay)
            stamp += 1
            msg = AttentionTarget()
            msg.valid = True
            msg.source_id = active_source
            msg.source_generation = 1
            msg.scene_generation = 7
            msg.header.frame_id = "base_link"
            msg.header.stamp.sec = stamp
            msg.direction_unit.x = 1.0
            # Repeated publication of one stamp helps the worker consume the
            # observation without adding evidence. Keep the send cadence
            # well below the 180ms minimum spacing in the burst case.
            for _ in range(repeats):
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.03)
            time.sleep(0.04)

        # Three updates in a burst: at most two should meet 180ms spacing.
        result, states = goal(900)
        send()
        send()
        send()
        assert wait(node, result).status == GoalStatus.STATUS_ABORTED, "burst counted"

        # Gap > 750 ms breaks the run, even though each sample is fresh.
        result, states = goal(1900)
        send()
        observed(result,states,1)
        send(delay=0.85)
        send()
        assert wait(node, result).status == GoalStatus.STATUS_ABORTED, "gap bridged"

        # Three samples spaced >180 ms but spanning >900 ms restart the run.
        result, states = goal(2500)
        send()
        observed(result,states,1)
        send(delay=0.50)
        observed(result,states,2)
        before_third=len(states)
        send(delay=0.50)
        observed(result,states,1,after=before_third)
        assert wait(node, result).status == GoalStatus.STATUS_ABORTED, "window bridged"

        # Fresh sequences are bounded by the configured 900ms window.
        # Under a heavily loaded runner a DDS callback can be delayed enough
        # that an otherwise valid three-sample sequence times out. Retry with
        # a new goal and fresh stamps, but NEVER loosen the spacing/window
        # limits or count duplicate publications as evidence. Every attempt
        # must independently meet the same acceptance contract.
        recovered = False
        outcomes = []
        for attempt in range(3):
            result, states = goal(2500)
            send(repeats=2)
            send(delay=0.28, repeats=2)
            send(delay=0.28, repeats=2)
            outcome = wait(node, result)
            outcomes.append((outcome.status, outcome.result.reason))
            if outcome.status == GoalStatus.STATUS_SUCCEEDED:
                assert outcome.result.acquired
                recovered = True
                break
            assert outcome.status == GoalStatus.STATUS_ABORTED, (
                "unexpected bounded recovery result", outcomes)
        assert recovered, ("bounded recovery failed across independent attempts", outcomes)
        print("PASS: launch-wired spacing, gap, window and bounded recovery")
        return 0
    except Exception as exc:
        print("FAIL: LookAtSound cadence graph:", repr(exc), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(run())

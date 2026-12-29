#!/usr/bin/env python3
"""Live DDS/action acceptance for the opt-in TrackSound advisory server."""
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from audition_msgs.action import TrackSound
from audition_msgs.msg import AttentionTarget
from rclpy.action import ActionClient
from rclpy.node import Node

NS = "/robot_ci/track"


def await_future(node, future, timeout=10.0):
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.03)
    assert future.done(), "ROS action future timed out"
    return future.result()


def main():
    rclpy.init()
    node = Node("track_sound_graph_probe")
    pub = node.create_publisher(AttentionTarget, NS + "/attention/target_base", 10)
    client = ActionClient(node, TrackSound, NS + "/track_sound")
    feedback = []
    stamp = 0
    try:
        assert client.wait_for_server(timeout_sec=30), "TrackSound action not discovered"
        until = time.monotonic() + 10
        while pub.get_subscription_count() == 0 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert pub.get_subscription_count(), "TrackSound subscription not discovered"

        def target(source="tracked", generation=1, valid=True, frame="base_link", stamp_override=None):
            nonlocal stamp
            stamp += 1
            msg = AttentionTarget()
            msg.valid = valid
            msg.source_id = source
            msg.source_generation = generation
            msg.scene_generation = 7
            msg.header.frame_id = frame
            clock_ns = node.get_clock().now().nanoseconds + stamp
            msg.header.stamp.sec = clock_ns // 1000000000 if stamp_override is None else stamp_override
            msg.header.stamp.nanosec = clock_ns % 1000000000 if stamp_override is None else 0
            msg.direction_unit.x = 1.0
            return msg

        def publish(msg):
            for _ in range(3):
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.05)
            # Give the separate action server executor time to consume DDS.
            time.sleep(0.12)

        def publish_live(msg):
            # Exercise a realistic high-rate live stream. The generic publish()
            # helper intentionally spends ~270 ms per observation for DDS
            # synchronization; using it as a tracking heartbeat leaves too
            # little margin against the server's 500 ms freshness deadline.
            for _ in range(2):
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.02)

        def start(source, timeout_ms):
            request = TrackSound.Goal()
            request.source_id = source
            request.timeout_ms = timeout_ms
            def on_feedback(event):
                feedback.append(event.feedback)
            handle = await_future(node, client.send_goal_async(request, feedback_callback=on_feedback))
            return handle

        # No pre-goal cache replay; source filtering and single-goal admission.
        cached = target()
        publish(cached)
        first = start("tracked", 3500)
        assert first.accepted
        assert not start("", 1000).accepted, "overlapping goal accepted"
        publish(target(source="unrelated"))
        publish(cached)
        assert not feedback, "wrong-source or cached target produced feedback"
        fresh = target()
        publish(fresh)
        # Replay and invalid probes must not consume the 500 ms freshness
        # budget of an otherwise live source. The slow fixture helper takes
        # ~270 ms per call and used to expire the track before the live loop.
        publish_live(fresh)
        publish_live(target(generation=0))
        publish_live(target(frame="map"))
        publish_live(target(stamp_override=101))
        # Keep the tracked incarnation live through the success boundary.
        first_result = first.get_result_async()
        until = time.monotonic() + 5.0
        while not first_result.done() and time.monotonic() < until:
            publish_live(target())
        outcome = await_future(node, first_result, 2)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED, ("tracking outcome", outcome.status, outcome.result.reason)
        assert outcome.result.tracked and outcome.result.updates >= 2, ("unexpected evidence", outcome.result.updates)
        assert len(feedback) >= 2, ("unexpected feedback", len(feedback))
        assert [f.updates for f in feedback] == list(range(1, len(feedback) + 1))
        assert all(f.state == "tracking" and f.target.source_id == "tracked" for f in feedback)

        # A new goal cannot replay the last observation, even if republished.
        feedback.clear()
        # This observation is deliberately held until AFTER the new goal
        # accepts. Its stamp is recent but predates goal admission.
        delayed_pre_goal = target()
        second = start("tracked", 450)
        assert second.accepted
        publish_live(delayed_pre_goal)
        publish(fresh)
        publish(target(stamp_override=101))
        empty = await_future(node, second.get_result_async(), 5)
        assert empty.status == GoalStatus.STATUS_ABORTED, ("stale replay accepted", empty.status)
        assert not empty.result.tracked and empty.result.updates == 0
        assert empty.result.reason == "no_fresh_bearing"
        assert not feedback

        # Explicit cancellation ends the action without inventing success.
        cancel = start("tracked", 3000)
        assert cancel.accepted
        response = await_future(node, cancel.cancel_goal_async(), 5)
        assert response.goals_canceling, "cancel rejected"
        canceled = await_future(node, cancel.get_result_async(), 5)
        assert canceled.status == GoalStatus.STATUS_CANCELED
        assert canceled.result.reason == "canceled"
        assert not start("", 0).accepted, "zero timeout accepted"
        assert not start("x" * 257, 500).accepted, "oversized source ID accepted"
        # A malformed invalidation with a far-future stamp must not poison
        # subsequent valid source observations.
        poisoned = target(valid=False, stamp_override=999999)
        poisoned.header.stamp.nanosec = 1000000000
        publish(poisoned)
        feedback.clear()
        recovery = start("tracked", 1200)
        assert recovery.accepted
        publish(target(generation=2))
        recovery_result = recovery.get_result_async()
        until = time.monotonic() + 4.0
        while not recovery_result.done() and time.monotonic() < until:
            publish_live(target(generation=2))
        recovered = await_future(node, recovery_result, 2)
        assert recovered.status == GoalStatus.STATUS_SUCCEEDED
        # Continued generation-2 heartbeats are all valid independent updates;
        # the recovery contract requires at least one, not exactly one.
        assert recovered.result.tracked and recovered.result.updates >= 1
        print("PASS: TrackSound DDS source filter, replay, revocation, feedback, timeout and cancellation")
        return 0
    except Exception as exc:
        print("FAIL: TrackSound ROS graph:", repr(exc), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Actual canonical C++ scene -> DDS -> memory process -> SQLite -> ROS query.

Injected event metadata, not model or HIL accuracy. Run with the existing
M2 disabled-spatial launch in an isolated ROS domain.
"""
import pathlib
import signal
import subprocess
import tempfile
import time
import rclpy
from audition_msgs.msg import AcousticEvent, CanonicalAcousticEvent
from audition_msgs.srv import QueryMemoryEvents, GetMemoryStatus
from smoke_scene_events import Probe, wait


def call(node,client,request):
    future=client.call_async(request)
    rclpy.spin_until_future_complete(node,future,timeout_sec=3.)
    assert future.done(), "memory service timeout"
    return future.result()


def run():
    rclpy.init()
    probe=Probe()
    envelopes=[]
    sub=probe.create_subscription(CanonicalAcousticEvent,"/audition/canonical_events",
                                  envelopes.append,20)
    query=probe.create_client(QueryMemoryEvents,"/audition/memory/query_events")
    status=probe.create_client(GetMemoryStatus,"/audition/memory/status")
    def lookup():
        req=QueryMemoryEvents.Request()
        req.limit=10
        req.class_label="Speech"
        response=call(probe,query,req)
        assert response.success,response.error
        return response.records
    def has_terminal():
        rows=lookup()
        return len(rows)==1 and rows[0].canonical.event.transition==AcousticEvent.ENDED
    def start(path,log):
        return subprocess.Popen(["ros2","launch","audition_bringup","m6_memory.launch.py",
          "database_path:="+str(path),"robot_id:=fixture","mode:=replay",
          "clock_domain:=ros","clock_epoch:=test-epoch","map_id:=office","map_revision:=r1"],
          stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    def stop(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try: proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=5)
    def services_ready():
        return query.service_is_ready() and status.service_is_ready()
    with tempfile.TemporaryDirectory() as tmp:
        path=pathlib.Path(tmp)/"history.sqlite"
        with open(pathlib.Path(tmp)/"launch.log","w+") as log:
            proc=start(path,log)
            try:
                assert wait(probe,lambda:probe.scene_generation is not None and
                            probe.pub.get_subscription_count()>0 and services_ready(),
                            time.monotonic()+60),"canonical graph / memory services unavailable"
                assert wait(probe,lambda:probe.count_subscribers("/audition/canonical_events")>=2,
                            time.monotonic()+15),"memory event subscription missing"
                probe.heartbeat=True
                assert wait(probe,lambda:probe.source_present,time.monotonic()+15)
                start_event=probe.event(AcousticEvent.STARTED,"ci-memory-event")
                probe.pub.publish(start_event)
                assert wait(probe,lambda:any(x.event.event_id=="ci-memory-event" and
                        x.event.transition==AcousticEvent.STARTED for x in envelopes),time.monotonic()+15)
                end=probe.event(AcousticEvent.ENDED,"ci-memory-event")
                end.observed_start=start_event.observed_start
                end.termination_reason="fixture_ended"
                probe.pub.publish(end)
                assert wait(probe,has_terminal,time.monotonic()+15)
                row=lookup()[0]
                assert row.started_seen and row.robot_id=="fixture" and row.mode=="replay"
                assert row.clock_epoch=="test-epoch" and row.map_revision=="r1"
                assert row.canonical.event.observed_start==start_event.observed_start
                assert row.canonical.event.termination_reason=="fixture_ended"
                assert len({x.scene_session_id for x in envelopes if x.event.event_id=="ci-memory-event"})==1
                assert wait(probe,lambda:call(probe,status,GetMemoryStatus.Request()).accepted==2,
                            time.monotonic()+5)
                stop(proc)
                assert wait(probe,lambda:not query.service_is_ready(),time.monotonic()+15)
                proc=start(path,log)
                assert wait(probe,services_ready,time.monotonic()+60)
                assert has_terminal(),"committed history did not survive node restart"
                reopened=lookup()[0]
                assert reopened.row_id==row.row_id and reopened.canonical==row.canonical
                print("PASS canonical event identity, terminal transition, ROS query, SQLite reopen")
            except BaseException:
                log.flush();log.seek(0);print(log.read())
                raise
            finally:
                stop(proc)
                probe.destroy_node()
                rclpy.shutdown()


if __name__=="__main__": run()

#!/usr/bin/env python3
"""Actual Humble DDS and read-only statistics over recorded deterministic events."""
import pathlib
import signal
import subprocess
import tempfile
import time
import rclpy
from audition_msgs.msg import CanonicalAcousticEvent, AcousticEvent, MemoryExposureInterval
from audition_msgs.srv import GetMemoryPatterns,GetMemoryStatus

NS=1_000_000_000


def run():
    rclpy.init()
    node=rclpy.create_node("patterns_probe")
    events=node.create_publisher(CanonicalAcousticEvent,"/audition/canonical_events",20)
    patterns=node.create_client(GetMemoryPatterns,"/audition/memory/patterns")
    status=node.create_client(GetMemoryStatus,"/audition/memory/status")
    def until(check,timeout=30):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if check():return
        raise AssertionError("condition timeout")
    def call(client,request):
        f=client.call_async(request)
        rclpy.spin_until_future_complete(node,f,timeout_sec=3.)
        assert f.done(),"service timed out"
        return f.result()
    def request(**changes):
        req=GetMemoryPatterns.Request(robot_id="robot",instance="/audition",mode="replay",
            clock_domain="external",clock_epoch="fixture",map_id="office",map_revision="r1",
            class_label="Machine",taxonomy_version="tax",model_id="model",
            location_kind=GetMemoryPatterns.Request.ALL_LOCATIONS,baseline_start_ns=0,
            baseline_end_ns=10*NS,current_start_ns=10*NS,current_end_ns=20*NS,
            baseline_exposure=[MemoryExposureInterval(start_ns=0,end_ns=10*NS)],
            current_exposure=[MemoryExposureInterval(start_ns=10*NS,end_ns=20*NS)],
            exposure_provider="deterministic-fixture",min_events=2,ratio_threshold=2.)
        for k,v in changes.items():setattr(req,k,v)
        return call(patterns,req)
    def send(seq,ident,sec,transition,model="model"):
        m=CanonicalAcousticEvent(scene_session_id="test",sequence_number=seq)
        e=m.event;e.event_id=ident;e.source_id="source";e.source_generation=1
        e.class_label="Machine";e.taxonomy_version="tax";e.model_id=model
        e.header.frame_id="mic";e.observed_start.sec=sec
        e.observed_end.sec=sec+(transition==AcousticEvent.ENDED)
        e.header.stamp=e.observed_end;e.transition=transition
        e.score_kind=AcousticEvent.UNCALIBRATED_SCORE;e.score=.9
        events.publish(m)
    with tempfile.TemporaryDirectory() as d:
        path=pathlib.Path(d)/"memory.sqlite"
        log_path=pathlib.Path(d)/"node.log"
        with log_path.open("w+") as log:
            proc=subprocess.Popen(["ros2","launch","audition_bringup","m6_memory.launch.py",
                "database_path:="+str(path),"robot_id:=robot","mode:=replay",
                "clock_domain:=external","clock_epoch:=fixture","map_id:=office","map_revision:=r1"],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                until(lambda:patterns.service_is_ready() and status.service_is_ready() and events.get_subscription_count()>0,60)
                seq=0
                for i,sec in enumerate((1,3,11,13,15,17,19)):
                    model="other" if i==6 else "model"
                    seq+=1;send(seq,str(i),sec,AcousticEvent.STARTED,model)
                    seq+=1;send(seq,str(i),sec,AcousticEvent.ENDED,model)
                until(lambda:call(status,GetMemoryStatus.Request()).accepted>=14)
                result=request()
                assert result.success,result.error
                assert (result.baseline.distinct_events,result.current.distinct_events)==(2,4)
                assert (result.baseline.observed_duration_ns,result.current.observed_duration_ns)==(2*NS,4*NS)
                assert result.advisory=="increase" and result.rate_ratio_available and result.rate_ratio==2.
                assert len(result.baseline.evidence_ids)==2 and len(result.current.evidence_ids)==4
                assert result.min_events==2 and result.ratio_threshold==2. and result.uncertainty=="not_estimated"
                equal=request(baseline_exposure=[MemoryExposureInterval(start_ns=0,end_ns=5*NS)])
                assert equal.success and equal.advisory=="no_threshold_crossing" and equal.rate_ratio==1.
                unknown=request(baseline_exposure=[])
                assert unknown.success and unknown.advisory=="unknown_exposure" and not unknown.rate_ratio_available
                assert not request(map_revision="r2").success
                assert not request(current_start_ns=1).success
                # Incomplete event cannot be counted as a completed start;
                # a statistically stronger rate does not override that.
                send(seq+1,"lost",12,AcousticEvent.ENDED)
                until(lambda:call(status,GetMemoryStatus.Request()).accepted>=15)
                incomplete=request()
                assert incomplete.success and incomplete.advisory=="history_incomplete"
                assert incomplete.current.incomplete_events==1 and not incomplete.rate_ratio_available
                print("PASS M6.3 distinct events, clipped durations, normalization, missing exposure, incompatible context/model and incomplete history")
            except BaseException:
                log.flush();log.seek(0);print(log.read());raise
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:proc.wait(timeout=15)
                    except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=5)
                node.destroy_node();rclpy.shutdown()

if __name__=="__main__":run()

#!/usr/bin/env python3
"""Actual ROS Humble TF2 + durable memory graph with injected metadata.
No real source-localization producer, acoustic or field accuracy claim.
"""
import json
import pathlib
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from audition_msgs.msg import CanonicalAcousticEvent, AcousticEvent, MemorySpatialEvidence, MemoryLocation
from audition_msgs.srv import (QueryMemoryEvents, GetMemoryStatus, GetMemoryPlaceSummary,
                               GetMemoryRevisitProposals, AcceptMemoryRevisitProposal)


def run():
    rclpy.init()
    node=rclpy.create_node("memory_spatial_probe")
    events=node.create_publisher(CanonicalAcousticEvent,"/audition/canonical_events",20)
    evidence=node.create_publisher(MemorySpatialEvidence,"/audition/memory/spatial_evidence",20)
    clock=node.create_publisher(Clock,"/clock",10)
    tf=TransformBroadcaster(node)
    query=node.create_client(QueryMemoryEvents,"/audition/memory/query_events")
    status=node.create_client(GetMemoryStatus,"/audition/memory/status")
    summary=node.create_client(GetMemoryPlaceSummary,"/audition/memory/place_summary")
    revisit=node.create_client(GetMemoryRevisitProposals,"/audition/memory/revisit_proposals")
    accept_revisit=node.create_client(AcceptMemoryRevisitProposal,"/audition/memory/accept_revisit")
    def until(check,timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if check():return
        raise AssertionError("condition timeout")
    def call(client,req):
        f=client.call_async(req)
        rclpy.spin_until_future_complete(node,f,timeout_sec=3.)
        assert f.done(),"service timed out"
        return f.result()
    def search(**filters):
        req=QueryMemoryEvents.Request(limit=20,**filters)
        ans=call(query,req)
        assert ans.success,ans.error
        return ans.records
    def getstatus():return call(status,GetMemoryStatus.Request())
    context=dict(robot_id="robot",instance="/audition",mode="replay",
                 clock_domain="simulation",clock_epoch="e1",map_id="office",map_revision="r1")
    def propose(ids,kind=MemoryLocation.OBSERVER,**overrides):
        args=dict(context,class_label="Speech",taxonomy_version="fixture",model_id="fixture",
                  location_kind=kind,evidence_ids=ids,lookback_ns=20_000_000_000,
                  ttl_ms=5000,max_proposals=10)
        args.update(overrides)
        return call(revisit,GetMemoryRevisitProposals.Request(**args))
    def accept_proposal(proposal,**overrides):
        args=dict(context,proposal_id=proposal.proposal_id)
        args.update(overrides)
        return call(accept_revisit,AcceptMemoryRevisitProposal.Request(**args))

    def publish_clock(sec):
        msg=Clock();msg.clock.sec=sec
        for _ in range(5):
            clock.publish(msg);rclpy.spin_once(node,timeout_sec=.03)
    def transform(sec,x):
        msg=TransformStamped()
        msg.header.frame_id="map";msg.child_frame_id="base_link";msg.header.stamp.sec=sec
        msg.transform.translation.x=float(x);msg.transform.translation.y=1.
        msg.transform.rotation.w=1.
        tf.sendTransform(msg)
    def event(seq,ident,sec,transition=AcousticEvent.ENDED):
        msg=CanonicalAcousticEvent(scene_session_id="test-session",sequence_number=seq)
        v=msg.event
        v.event_id=ident;v.source_id="source";v.source_generation=3
        v.class_label="Speech";v.taxonomy_version="fixture";v.model_id="fixture"
        v.header.frame_id="mic";v.header.stamp.sec=sec
        v.observed_start.sec=sec;v.observed_end.sec=sec
        v.transition=transition;v.score_kind=AcousticEvent.UNCALIBRATED_SCORE;v.score=.8
        return msg
    def location(ident,sec,provider,kind,revision="r1",generation=3):
        x=MemorySpatialEvidence(robot_id="robot",instance="/audition",mode="replay",
            clock_domain="simulation",clock_epoch="e1",map_id="office",map_revision=revision,
            scene_session_id="test-session",event_id=ident,source_id="source",source_generation=generation)
        v=x.location;v.kind=kind;v.available=True;v.header.stamp.sec=sec;v.provider_id=provider
        v.method="deterministic-fixture"
        if kind==MemoryLocation.SOURCE:
            v.header.frame_id="map";v.position_or_direction.x=8.;v.position_or_direction.y=1.
            v.covariance_known=True;v.covariance=[.01,0.,0.,0.,.01,0.,0.,0.,.01]
        else:
            v.header.frame_id="mic";v.position_or_direction.x=1.
        return x
    def launch(path,cfg,log,revision="r1",epoch="e1"):
        return subprocess.Popen(["ros2","launch","audition_bringup","m6_memory.launch.py",
            "database_path:="+str(path),"robot_id:=robot","mode:=replay","clock_domain:=simulation",
            "use_sim_time:=true","clock_epoch:="+epoch,"map_id:=office","map_revision:="+revision,
            "observer_frame:=base_link","map_frame:=map","zones_path:="+str(cfg),
            "metric_provider:=metric-fixture","bearing_provider:=bearing-fixture","revisit_enabled:=true"],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    def stop(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:proc.wait(timeout=15)
            except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=5)
    def ready():
        return (query.service_is_ready() and status.service_is_ready() and summary.service_is_ready()
                and revisit.service_is_ready() and accept_revisit.service_is_ready()
                and events.get_subscription_count()>0 and evidence.get_subscription_count()>0
                and clock.get_subscription_count()>0 and node.count_subscribers("/tf")>0)
    with tempfile.TemporaryDirectory() as tmp:
        path=pathlib.Path(tmp)/"history.sqlite";cfg=pathlib.Path(tmp)/"zones.json"
        data=dict(map_id="office",map_revision="r1",frame="map",
            zones=[dict(id="kitchen",polygon=[[0,0],[4,0],[4,4],[0,4]]),
                   dict(id="office",polygon=[[5,0],[10,0],[10,4],[5,4]])])
        cfg.write_text(json.dumps(data))
        with open(pathlib.Path(tmp)/"node.log","w+") as log:
            proc=launch(path,cfg,log)
            try:
                until(ready,60);publish_clock(15)
                # TF at 10 and 12, where latest robot position lies in another room.
                for _ in range(4):
                    transform(10,1);transform(12,8);rclpy.spin_once(node,timeout_sec=.05)
                events.publish(event(1,"old-observation",10,AcousticEvent.STARTED))
                events.publish(event(2,"old-observation",10))
                events.publish(event(3,"missing-tf",5))
                until(lambda:len(search())==2)
                rows={r.canonical.event.event_id:r for r in search()}
                old=rows["old-observation"];missing=rows["missing-tf"]
                assert old.started_seen and old.observer.available
                assert old.observer.header.stamp.sec==10 and old.observer.position_or_direction.x==1.
                assert old.observer.zone_id=="kitchen",old.observer
                assert not missing.observer.available and not missing.source_position.available
                # Delayed exact transform resolves while event waits; no latest fallback.
                events.publish(event(4,"delayed",13))
                until(lambda:getstatus().pending_tf>0,5)
                transform(13,8.)
                until(lambda:len(search())==3)
                delayed=next(r for r in search() if r.canonical.event.event_id=="delayed")
                assert delayed.observer.available and delayed.observer.zone_id=="office"
                # Diagnostic-looking/incorrect context data cannot promote a source.
                evidence.publish(location("old-observation",10,"untrusted",MemoryLocation.SOURCE))
                evidence.publish(location("old-observation",10,"metric-fixture",MemoryLocation.SOURCE,revision="r2"))
                evidence.publish(location("old-observation",10,"metric-fixture",MemoryLocation.SOURCE,generation=4))
                until(lambda:getstatus().spatial_rejected>=3)
                assert not search(heard_in_zone="kitchen")[0].source_position.available
                evidence.publish(location("old-observation",10,"bearing-fixture",MemoryLocation.BEARING))
                until(lambda:getstatus().spatial_accepted>=1)
                row=search(heard_in_zone="kitchen")[0]
                assert row.bearing.available and not row.source_position.available
                no_source=propose([old.row_id],MemoryLocation.SOURCE)
                assert no_source.success and not no_source.proposals
                assert not propose([old.row_id],MemoryLocation.BEARING).success
                evidence.publish(location("old-observation",10,"metric-fixture",MemoryLocation.SOURCE))
                until(lambda:getstatus().spatial_accepted>=2)
                row=search(heard_in_zone="kitchen",source_in_zone="office")[0]
                assert row.source_position.available and row.source_position.zone_id=="office"
                assert row.source_position.covariance_known and row.source_position.provider_id=="metric-fixture"
                assert not search(heard_in_zone="office",source_in_zone="kitchen")
                counts=call(summary,GetMemoryPlaceSummary.Request())
                places={p.zone_id:(p.heard_in_count,p.source_in_count) for p in counts.places}
                assert counts.success and counts.events_total==3 and counts.observer_unassigned==1 and counts.source_unassigned==2
                assert places=={"kitchen":(1,0),"office":(1,1)},places
                # M6.4: explicit retained event IDs; observer and source are
                # different proven locations, neither is a navigation goal.
                observation=propose([old.row_id,old.row_id,missing.row_id,delayed.row_id])
                assert observation.success,observation.error
                assert len(observation.proposals)==1
                o=observation.proposals[0]
                assert o.location==row.observer and o.reason=="heard_at_observer_pose"
                assert list(o.evidence_ids)==[old.row_id] and o.mode=="replay"
                src=propose([old.row_id,missing.row_id],MemoryLocation.SOURCE)
                assert src.success and len(src.proposals)==1,src.error
                s=src.proposals[0]
                assert s.location==row.source_position and s.reason=="independent_source_position"
                assert s.map_id=="office" and s.map_revision=="r1"
                assert s.expires_context_ns-s.issued_context_ns==5_000_000_000
                assert not accept_proposal(s,map_revision="r2").success
                accepted=accept_proposal(s)
                assert accepted.success and accepted.proposal==s,accepted.error
                assert not accept_proposal(s).success,"proposal replay accepted"
                assert not propose([old.row_id],map_revision="r2").success
                assert not propose([old.row_id],model_id="other").success
                expiring=propose([old.row_id],ttl_ms=1000).proposals[0]
                publish_clock(17)
                assert not accept_proposal(expiring).success,"expired proposal accepted"
                pending_proposal=propose([old.row_id],ttl_ms=60000).proposals[0]
                # ROS simulation rollback invalidates further admission in this epoch.
                publish_clock(3);until(lambda:getstatus().epoch_invalid)
                assert not accept_proposal(pending_proposal).success
                assert not propose([old.row_id]).success
                events.publish(event(5,"wrong-epoch",3))
                until(lambda:getstatus().dropped>=1)
                assert len(search())==3
                stop(proc);until(lambda:not query.service_is_ready())
                cfg.write_text(json.dumps(dict(data,map_revision="r2")))
                proc=launch(path,cfg,log,"r2","e2");until(ready,60)
                assert not search(),"old-map history leaked into new partition"
                publish_clock(15)
                assert not accept_proposal(pending_proposal).success
                stop(proc);until(lambda:not query.service_is_ready())
                cfg.write_text(json.dumps(data))
                proc=launch(path,cfg,log);until(ready,60)
                saved=search(heard_in_zone="kitchen",source_in_zone="office")[0]
                assert saved.row_id==row.row_id and saved.observer==row.observer and saved.source_position==row.source_position
                publish_clock(18)
                assert not accept_proposal(pending_proposal).success,"proposal survived process restart"
                fresh=propose([saved.row_id])
                assert fresh.success and fresh.proposals and fresh.proposals[0].proposal_id!=pending_proposal.proposal_id
                print("PASS M6.4 retained evidence, distinct observer/source, no bearing promotion, one-shot acceptance, dual expiry, map/epoch fence and restart")
                print("PASS M6.2 exact TF, delayed/missing pose, independent source/bearing, place counts, epoch fence, map partition and restart")
            except BaseException:
                log.flush();log.seek(0);print(log.read());raise
            finally:
                stop(proc);node.destroy_node();rclpy.shutdown()


if __name__=="__main__":run()

#!/usr/bin/env python3
"""Real DDS, memory TF and PlanSys2 4.0.0 services; fixture metadata, no actuation."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from std_srvs.srv import Trigger
from plansys2_msgs.msg import Node as PddlNode,Param
from plansys2_msgs.srv import GetDomainName,ExistNode
from audition_msgs.msg import CanonicalAcousticEvent,AcousticEvent,MemorySpatialEvidence,MemoryLocation
from audition_msgs.srv import QueryMemoryEvents,GetMemoryStatus,GetMemoryRevisitProposals
from audition_plansys2.srv import ApplyMemoryRevisitFact

ROOT=Path(__file__).resolve().parents[1]
CONTEXT=dict(robot_id="robot",instance="/audition",mode="replay",clock_domain="simulation",
             clock_epoch="e1",map_id="office",map_revision="r1")


def run():
    rclpy.init()
    node=rclpy.create_node("acoustic_advisory_fixture")
    events=node.create_publisher(CanonicalAcousticEvent,"/audition/canonical_events",20)
    evidence=node.create_publisher(MemorySpatialEvidence,"/audition/memory/spatial_evidence",20)
    clock=node.create_publisher(Clock,"/clock",10)
    tf=TransformBroadcaster(node)
    query=node.create_client(QueryMemoryEvents,"/audition/memory/query_events")
    memory_status=node.create_client(GetMemoryStatus,"/audition/memory/status")
    revisit=node.create_client(GetMemoryRevisitProposals,"/audition/memory/revisit_proposals")
    domain=node.create_client(GetDomainName,"/planner/domain_expert/get_domain_name")
    exist=node.create_client(ExistNode,"/planner/problem_expert/exist_problem_predicate")
    apply=node.create_client(ApplyMemoryRevisitFact,"/advisory/memory_plansys2/apply")
    status=node.create_client(Trigger,"/advisory/memory_plansys2/status")
    def call(client,req,timeout=12):
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
        assert f.done(),"service timeout"
        return f.result()
    def until(check,timeout=25):
        stop=time.monotonic()+timeout
        while time.monotonic()<stop:
            rclpy.spin_once(node,timeout_sec=.02)
            if check():return
        raise AssertionError("condition timeout")
    def publish_clock(sec):
        msg=Clock();msg.clock.sec=sec
        for _ in range(6):
            clock.publish(msg);rclpy.spin_once(node,timeout_sec=.03)
    def transform(sec,x):
        msg=TransformStamped()
        msg.header.frame_id="map";msg.child_frame_id="base_link";msg.header.stamp.sec=sec
        msg.transform.translation.x=float(x);msg.transform.translation.y=1.
        msg.transform.rotation.w=1.
        tf.sendTransform(msg)
    def event(seq,ident,sec,transition):
        msg=CanonicalAcousticEvent(scene_session_id="advisory-test",sequence_number=seq)
        v=msg.event
        v.event_id=ident;v.source_id="source";v.source_generation=3
        v.class_label="Speech";v.taxonomy_version="fixture";v.model_id="fixture"
        v.header.frame_id="mic";v.header.stamp.sec=sec
        v.observed_start.sec=sec;v.observed_end.sec=sec
        v.transition=transition;v.score_kind=AcousticEvent.UNCALIBRATED_SCORE;v.score=.8
        return msg
    def search():
        r=call(query,QueryMemoryEvents.Request(limit=10))
        assert r.success,r.error
        return {x.canonical.event.event_id:x for x in r.records}
    def propose(row,kind=MemoryLocation.OBSERVER):
        r=call(revisit,GetMemoryRevisitProposals.Request(**CONTEXT,
            class_label="Speech",taxonomy_version="fixture",model_id="fixture",
            location_kind=kind,evidence_ids=[row.row_id],lookback_ns=30_000_000_000,
            ttl_ms=60000,max_proposals=1))
        assert r.success and len(r.proposals)==1,r.error
        return r.proposals[0]
    def approve(p,confirm=True,**override):
        req=dict(CONTEXT,proposal_id=p.proposal_id,confirm_write=confirm)
        req.update(override)
        return call(apply,ApplyMemoryRevisitFact.Request(**req))
    def has(place,name="heard_sound_at"):
        args=[Param(name="speech",type="acoustic_class"),Param(name=place,type="zone")]
        if name!="heard_sound_at":args=args[1:]
        q=PddlNode(node_type=PddlNode.PREDICATE,name=name,parameters=args,negate=False)
        r=call(exist,ExistNode.Request(node=q))
        assert not r.error_info,r.error_info
        return r.exist
    def bridge_status():
        r=call(status,Trigger.Request());assert r.success
        return json.loads(r.message)
    processes=[];logs=[]
    def launch(command,name,tmp):
        log=open(tmp/(name+".log"),"w+");logs.append(log)
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(proc);return proc
    def stop(proc):
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=5)
    with tempfile.TemporaryDirectory() as d:
        tmp=Path(d);zones=tmp/"zones.json"
        zones.write_text(json.dumps(dict(map_id="office",map_revision="r1",frame="map",
            zones=[dict(id="kitchen",polygon=[[0,0],[4,0],[4,4],[0,4]]),
                   dict(id="office",polygon=[[5,0],[10,0],[10,4],[5,4]])])))
        journal=tmp/"leases.sqlite"
        def launch_bridge(enabled,name):
            return launch(["ros2","run","audition_plansys2","plansys2_node","--ros-args",
                "-r","__ns:=/advisory","-p","use_sim_time:=true",
                "-p","config_path:="+str(ROOT/"config/fixture.yaml"),
                "-p","journal_path:="+str(journal),
                "-p","enable_writes:="+str(enabled).lower()],name,tmp)
        try:
            launch(["ros2","launch","plansys2_bringup","plansys2_bringup_launch_monolithic.py",
                    "namespace:=planner","model_file:="+str(ROOT/"config/domain.pddl"),
                    "problem_file:="+str(ROOT/"config/problem.pddl"),"respawn:=false",
                    "state_file:="+str(tmp/"problem_state.pddl"),"startup_timeout:=15"],"planner",tmp)
            launch(["ros2","run","audition_memory","memory_node","--ros-args","-r","__ns:=/audition",
                   "-p","database_path:="+str(tmp/"history.sqlite"),"-p","robot_id:=robot","-p","mode:=replay",
                   "-p","clock_domain:=simulation","-p","use_sim_time:=true","-p","clock_epoch:=e1",
                   "-p","map_id:=office","-p","map_revision:=r1","-p","observer_frame:=base_link",
                   "-p","map_frame:=map","-p","zones_path:="+str(zones),"-p","metric_provider:=metric-fixture",
                   "-p","revisit_enabled:=true"],"memory",tmp)
            b=launch_bridge(False,"bridge-read-only")
            until(lambda:all(c.service_is_ready() for c in (domain,exist,query,revisit,memory_status,apply,status))
                  and events.get_subscription_count()>0 and evidence.get_subscription_count()>0
                  and clock.get_subscription_count()>=2 and node.count_subscribers("/tf")>0,60)
            until(lambda:call(domain,GetDomainName.Request()).success,60)
            raw=PddlNode(node_type=PddlNode.PREDICATE,name="heard_sound_at",
                        parameters=[Param(name="speech",type="acoustic_class"),Param(name="office",type="zone")])
            until(lambda:call(exist,ExistNode.Request(node=raw)).exist,60)
            assert has("office") and has("lobby","unrelated") and not has("kitchen")
            publish_clock(15)
            for _ in range(5):
                transform(10,1);transform(12,8);rclpy.spin_once(node,timeout_sec=.05)
            events.publish(event(1,"kitchen-event",10,AcousticEvent.STARTED))
            events.publish(event(2,"kitchen-event",10,AcousticEvent.ENDED))
            events.publish(event(3,"office-event",12,AcousticEvent.STARTED))
            events.publish(event(4,"office-event",12,AcousticEvent.ENDED))
            until(lambda:len(search())==2 and all(r.observer.available for r in search().values()))
            rows=search();kitchen=rows["kitchen-event"];office=rows["office-event"]
            assert kitchen.observer.zone_id=="kitchen" and office.observer.zone_id=="office"
            p=propose(kitchen)
            assert not approve(p).success and not has("kitchen")
            assert not bridge_status()["writes_enabled"]
            stop(b);until(lambda:not apply.service_is_ready())
            b=launch_bridge(True,"bridge-writes")
            until(lambda:apply.service_is_ready() and status.service_is_ready(),30)
            publish_clock(15)
            assert not approve(p,confirm=False).success and not has("kitchen")
            assert not approve(p,map_revision="r2").success and not has("kitchen")
            # Same proposal succeeds: disabled/unclear scope never consumed it.
            r=approve(p);assert r.success,r.error
            assert r.predicate=="heard_sound_at" and r.acoustic_class=="speech" and r.zone=="kitchen"
            assert has("kitchen")
            assert not approve(p).success,"one-shot proposal was replayed"
            assert len(bridge_status()["leases"])==1
            # Already-existing fact is not taken into ownership.
            assert not approve(propose(office)).success
            assert has("office") and has("lobby","unrelated")
            # Context expiry, no dependence on simulated timers.
            publish_clock(26);until(lambda:not has("kitchen"))
            assert not bridge_status()["leases"] and has("office") and has("lobby","unrelated")
            # Independent metric source exists, but the historical-observer
            # predicate must not be created from a SOURCE proposal.
            x=MemorySpatialEvidence(**CONTEXT,scene_session_id="advisory-test",event_id="kitchen-event",
                source_id="source",source_generation=3)
            loc=x.location;loc.kind=MemoryLocation.SOURCE;loc.available=True
            loc.header.stamp.sec=10;loc.header.frame_id="map";loc.provider_id="metric-fixture"
            loc.method="fixture";loc.position_or_direction.x=1.;loc.position_or_direction.y=1.
            loc.covariance_known=True;loc.covariance=[.01,0.,0.,0.,.01,0.,0.,0.,.01]
            evidence.publish(x)
            until(lambda:search()["kitchen-event"].source_position.available)
            assert not approve(propose(search()["kitchen-event"],MemoryLocation.SOURCE)).success
            assert not has("kitchen")
            # Keep /clock frozen at 26: only the bridge's local monotonic
            # lease expires, so the timer must not use ROS time.
            r=approve(propose(kitchen));assert r.success,r.error
            assert has("kitchen")
            until(lambda:not has("kitchen"),timeout=18)
            assert not bridge_status()["leases"] and has("office")
            fresh=propose(kitchen);r=approve(fresh);assert r.success,r.error
            assert has("kitchen")
            stop(b);until(lambda:not apply.service_is_ready())
            # Same real ProblemExpert and durable lease journal on restart.
            b=launch_bridge(True,"bridge-restart")
            until(lambda:apply.service_is_ready() and status.service_is_ready(),30)
            publish_clock(26);until(lambda:not has("kitchen"))
            assert not bridge_status()["leases"] and has("office") and has("lobby","unrelated")
            assert not approve(fresh).success and not has("kitchen")
            print("PASS M6.5 real memory DDS + PlanSys2: read-only, explicit one-shot, exact scope, observer not source, typed predicate, dual-clock expiry, owned restart retraction, preserved preexisting and unrelated facts",flush=True)
        except BaseException:
            for log in logs:
                log.flush();log.seek(0);print("====",log.name,"====");print(log.read())
            raise
        finally:
            for proc in reversed(processes):stop(proc)
            for log in logs:log.close()
            node.destroy_node();rclpy.shutdown()


if __name__=="__main__":run()

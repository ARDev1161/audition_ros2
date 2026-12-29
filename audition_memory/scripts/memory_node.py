#!/usr/bin/env python3
"""Opt-in ROS metadata history. Callbacks never write to the database."""
from pathlib import Path
import sys
import sqlite3
import time
import json
import hashlib
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformException
from audition_msgs.msg import (CanonicalAcousticEvent, MemoryEvent, MemoryLocation,
                               MemorySpatialEvidence, MemoryPlaceCount, MemoryWindowStats,
                               MemoryRevisitProposal)
from audition_msgs.srv import (QueryMemoryEvents, GetMemoryStatus, GetMemoryPlaceSummary, GetMemoryPatterns,
                               GetMemoryRevisitProposals, AcceptMemoryRevisitProposal)

# Source invocation and installed executable both supported, no external DB.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory_store import Context, Event, Writer, Enrichment, query_records, place_summary
from patterns import Window, analyze
from revisit import RevisitAdvisor
from spatial import (Places, Location, OBSERVER, BEARING, SOURCE,
                     observer_location, source_location)


def ns(time):
    return time.sec*1_000_000_000+time.nanosec


def stamp(msg,nanoseconds):
    msg.sec,msg.nanosec=divmod(nanoseconds,1_000_000_000)


def decode(envelope):
    e=envelope.event
    return Event(envelope.scene_session_id,envelope.sequence_number,e.event_id,e.source_id,
                 e.source_generation,e.class_label,e.taxonomy_version,e.model_id,
                 e.header.frame_id,ns(e.header.stamp),ns(e.observed_start),ns(e.observed_end),
                 e.transition,e.score_kind,e.score,e.termination_reason)


def xyz(value):
    return (value.x,value.y,value.z)


def encode_location(value,kind):
    out=MemoryLocation()
    out.kind=kind
    if value is None:
        out.zone_status="unobserved"
        return out
    out.available=True
    stamp(out.header.stamp,value.stamp_ns)
    out.header.frame_id=value.frame
    out.provider_id=value.provider
    out.method=value.method
    out.position_or_direction.x,out.position_or_direction.y,out.position_or_direction.z=value.vector
    if value.origin:
        out.bearing_origin.x,out.bearing_origin.y,out.bearing_origin.z=value.origin
    if value.orientation:
        out.orientation.x,out.orientation.y,out.orientation.z,out.orientation.w=value.orientation
    out.covariance_known=bool(value.covariance)
    if value.covariance:out.covariance=list(value.covariance)
    out.zone_id=value.zone
    out.zone_status=value.zone_status
    return out


def encode(record,context):
    out=MemoryEvent()
    out.row_id=record.row_id
    out.robot_id=context.robot_id
    out.instance=context.instance
    out.mode=context.mode
    out.clock_domain=context.clock_domain
    out.clock_epoch=context.epoch
    out.map_id=context.map_id
    out.map_revision=context.map_revision
    out.started_seen=record.started_seen
    out.first_ingest_unix_ns=record.first_ingest_ns
    out.last_ingest_unix_ns=record.last_ingest_ns
    e=record.event
    out.canonical.scene_session_id=e.session
    out.canonical.sequence_number=e.sequence
    msg=out.canonical.event
    msg.event_id=e.event_id
    msg.source_id=e.source_id
    msg.source_generation=e.source_generation
    msg.class_label=e.class_label
    msg.taxonomy_version=e.taxonomy
    msg.model_id=e.model_id
    msg.header.frame_id=e.frame
    stamp(msg.header.stamp,e.stamp_ns)
    stamp(msg.observed_start,e.observed_start_ns)
    stamp(msg.observed_end,e.observed_end_ns)
    msg.transition=e.transition
    msg.score_kind=e.score_kind
    msg.score=e.score
    msg.termination_reason=e.reason
    out.observer=encode_location(record.observer,OBSERVER)
    out.bearing=encode_location(record.bearing,BEARING)
    out.source_position=encode_location(record.source,SOURCE)
    return out


def request_context(request):
    return Context(request.robot_id,request.instance,request.mode,request.clock_domain,
                   request.clock_epoch,request.map_id,request.map_revision)


def encode_revisit(p):
    c=p.context
    return MemoryRevisitProposal(proposal_id=p.proposal_id,
        robot_id=c.robot_id,instance=c.instance,mode=c.mode,clock_domain=c.clock_domain,
        clock_epoch=c.epoch,map_id=c.map_id,map_revision=c.map_revision,
        class_label=p.label,taxonomy_version=p.taxonomy,model_id=p.model,
        location=encode_location(p.location,p.location.kind),evidence_ids=list(p.evidence_ids),
        reason=p.reason,oldest_observed_start_ns=p.oldest_observed_start_ns,
        latest_observed_start_ns=p.latest_observed_start_ns,
        issued_context_ns=p.issued_context_ns,expires_context_ns=p.expires_context_ns,
        ttl_ms=p.ttl_ms)


class MemoryNode(Node):
    def __init__(self):
        super().__init__("acoustic_memory")
        def param(name,default):
            return self.declare_parameter(name,default).value
        path=param("database_path","")
        if not path or not Path(path).is_absolute():
            raise ValueError("database_path must be an explicit absolute path")
        self.path=Path(path)
        # rclpy.Node.context is the read-only DDS context, not our history partition.
        self._memory_context=Context(param("robot_id",""),self.get_namespace(),param("mode",""),
                             param("clock_domain",""),param("clock_epoch",""),
                             param("map_id",""),param("map_revision",""))
        self._memory_context.key()
        if self.get_parameter("use_sim_time").value and self._memory_context.clock_domain!="simulation":
            raise ValueError("use_sim_time requires explicit simulation clock context")
        self.observer_frame=param("observer_frame","")
        self.map_frame=param("map_frame","map")
        self.bearing_provider=param("bearing_provider","")
        self.metric_provider=param("metric_provider","")
        zone_path=param("zones_path","")
        self.tf_wait=param("tf_wait_ms",350)/1000.
        self.pending_max=param("pending_tf_depth",128)
        if not (0<=self.tf_wait<=2 and 1<=self.pending_max<=4096):
            raise ValueError("invalid TF wait or pending queue limit")
        if not self.map_frame or (self.observer_frame and self._memory_context.clock_domain not in ("ros","simulation")):
            raise ValueError("observer TF requires explicit ROS/simulation clock and map frame")
        if self.observer_frame and ((self._memory_context.clock_domain=="simulation")!=self.get_parameter("use_sim_time").value):
            raise ValueError("observer TF clock domain must match use_sim_time")
        self.places=Places.load(zone_path,self._memory_context,self.map_frame)
        self.spatial_enabled=bool(self.observer_frame or self.bearing_provider or self.metric_provider)
        revisit_enabled=param("revisit_enabled",False)
        if revisit_enabled and (self._memory_context.clock_domain not in ("ros","simulation") or
                (self._memory_context.clock_domain=="simulation")!=self.get_parameter("use_sim_time").value):
            raise ValueError("revisit requires matching ROS/simulation clock")
        self.revisit_advisor=(RevisitAdvisor(self.path,self._memory_context,self.map_frame,self.metric_provider)
                              if revisit_enabled else None)
        signature=None
        if self.spatial_enabled:
            signature=hashlib.sha256(json.dumps({"frame":self.places.frame,"polygons":self.places.polygons},
                        sort_keys=True,separators=(",",":")).encode()).hexdigest()
        self.pending=deque()
        self.epoch_invalid=False
        self.last_ros_ns=None
        self.tf_buffer=None
        if self.observer_frame:
            self.tf_buffer=Buffer(cache_time=Duration(seconds=15.))
            self.tf_listener=TransformListener(self.tf_buffer,self,spin_thread=False)
        # Node parameters are startup-only: prevent context and retention changes
        # from taking effect partially while the writer is live.
        from rcl_interfaces.msg import SetParametersResult
        self._fixed={"database_path","robot_id","mode","clock_domain","clock_epoch",
                     "map_id","map_revision","queue_depth","max_rows","max_sessions",
                     "max_age_s","quota_bytes","use_sim_time","observer_frame","map_frame","bearing_provider",
                     "metric_provider","zones_path","tf_wait_ms","pending_tf_depth","revisit_enabled"}
        limits=dict(queue_depth=param("queue_depth",128),max_rows=param("max_rows",10000),
                    max_sessions=param("max_sessions",2048),max_age_s=param("max_age_s",2592000),
                    quota_bytes=param("quota_bytes",67108864))
        self.writer=Writer(self.path,self._memory_context,spatial_signature=signature,**limits)
        self.add_on_set_parameters_callback(
            lambda params: SetParametersResult(successful=not any(p.name in self._fixed for p in params),
            reason="memory context and limits are startup-only"))
        qos=QoSProfile(depth=20,reliability=ReliabilityPolicy.RELIABLE)
        self.sub=self.create_subscription(CanonicalAcousticEvent,"canonical_events",self.on_event,qos)
        self.query=self.create_service(QueryMemoryEvents,"memory/query_events",self.on_query)
        self.status=self.create_service(GetMemoryStatus,"memory/status",self.on_status)
        self.summary=self.create_service(GetMemoryPlaceSummary,"memory/place_summary",self.on_summary)
        self.patterns=self.create_service(GetMemoryPatterns,"memory/patterns",self.on_patterns)
        if self.revisit_advisor is not None:
            self.revisit=self.create_service(GetMemoryRevisitProposals,"memory/revisit_proposals",self.on_revisit)
            self.revisit_accept=self.create_service(AcceptMemoryRevisitProposal,"memory/accept_revisit",self.on_revisit_accept)
        if self.bearing_provider or self.metric_provider:
            self.evidence_sub=self.create_subscription(MemorySpatialEvidence,"memory/spatial_evidence",self.on_evidence,qos)
        if self.spatial_enabled:
            self.drain_timer=self.create_timer(.02,self.drain,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def check_epoch(self):
        if self.epoch_invalid:return False
        if self._memory_context.clock_domain not in ("ros","simulation"):return True
        current=self.get_clock().now().nanoseconds
        if self.last_ros_ns is not None and current<self.last_ros_ns:
            self.epoch_invalid=True
            if self.revisit_advisor is not None:self.revisit_advisor.invalidate()
            self.writer.count("dropped",len(self.pending))
            self.pending.clear()
            self.get_logger().error("clock rollback: restart memory with a new clock_epoch")
            return False
        self.last_ros_ns=current
        return True

    def on_event(self,msg):
        event=decode(msg)
        if not self.check_epoch():
            self.writer.count("dropped");return
        if not event.valid():
            self.writer.count("rejected");return
        if not self.observer_frame:
            self.writer.submit(event);return
        if len(self.pending)>=self.pending_max:
            self.writer.count("dropped");return
        self.pending.append((event,time.monotonic()+self.tf_wait))
        self.drain()

    def observer_at(self,event):
        if not self.tf_buffer or event.observed_start_ns<=0:return None
        try:
            transform=self.tf_buffer.lookup_transform(self.map_frame,self.observer_frame,
                         Time(nanoseconds=event.observed_start_ns,clock_type=ClockType.ROS_TIME),
                         timeout=Duration(seconds=0.))
        except TransformException:
            return None
        if (transform.header.frame_id!=self.map_frame or transform.child_frame_id!=self.observer_frame or
                ns(transform.header.stamp)!=event.observed_start_ns):
            return None
        q=transform.transform.rotation
        return observer_location(event.observed_start_ns,self.map_frame,xyz(transform.transform.translation),
                                 (q.x,q.y,q.z,q.w),self.places)

    def drain(self):
        if not self.check_epoch():return
        # Preserve canonical publication order, including evidence received
        # after a pending event. Never block DDS on unavailable historical TF.
        for _ in range(16):
            if not self.pending:return
            value,deadline=self.pending[0]
            if isinstance(value,Enrichment):
                self.pending.popleft()
                self.writer.submit_enrichment(value)
                continue
            observer=self.observer_at(value)
            if observer is None and value.observed_start_ns>0 and time.monotonic()<deadline:return
            self.pending.popleft()
            self.writer.submit(value,observer)

    def on_evidence(self,msg):
        if not self.check_epoch():
            self.writer.count("spatial_rejected");return
        c=self._memory_context;v=msg.location
        if ((msg.robot_id,msg.instance,msg.mode,msg.clock_domain,msg.clock_epoch,msg.map_id,msg.map_revision)!=
                (c.robot_id,c.instance,c.mode,c.clock_domain,c.epoch,c.map_id,c.map_revision) or not v.available):
            self.writer.count("spatial_rejected");return
        loc=None
        stamp_ns=ns(v.header.stamp)
        if v.kind==SOURCE and self.metric_provider and v.provider_id==self.metric_provider and v.covariance_known:
            loc=source_location(stamp_ns,v.header.frame_id,v.provider_id,v.method,
                                xyz(v.position_or_direction),tuple(v.covariance),self.places)
        elif v.kind==BEARING and self.bearing_provider and v.provider_id==self.bearing_provider:
            loc=Location(BEARING,stamp_ns,v.header.frame_id,v.provider_id,v.method,
                         xyz(v.position_or_direction),origin=xyz(v.bearing_origin),
                         covariance=tuple(v.covariance) if v.covariance_known else ())
        if loc is None or not loc.valid():
            self.writer.count("spatial_rejected");return
        evidence=Enrichment(c.key(),msg.scene_session_id,msg.event_id,msg.source_id,msg.source_generation,loc)
        if not evidence.valid():
            self.writer.count("spatial_rejected");return
        if self.observer_frame:
            if len(self.pending)>=self.pending_max:
                self.writer.count("dropped");return
            self.pending.append((evidence,time.monotonic()))
            self.drain()
        else:self.writer.submit_enrichment(evidence)

    def on_query(self,request,response):
        try:
            rows=query_records(self.path,self._memory_context,after_id=request.after_row_id,
                               limit=request.limit,session=request.scene_session_id,
                               class_label=request.class_label,heard_in_zone=request.heard_in_zone,
                               source_in_zone=request.source_in_zone)
            response.records=[encode(row,self._memory_context) for row in rows]
            response.next_after_row_id=rows[-1].row_id if rows else request.after_row_id
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False
            response.error=str(exc)[:512]
        return response

    def on_summary(self,request,response):
        try:
            total,counts,missing_observer,missing_source=place_summary(self.path,self._memory_context,request.class_label)
            response.places=[MemoryPlaceCount(zone_id=zone,heard_in_count=counts.get(zone,[0,0])[0],
                              source_in_count=counts.get(zone,[0,0])[1]) for zone in sorted(set(self.places.polygons)|set(counts))]
            response.events_total=total
            response.observer_unassigned=missing_observer
            response.source_unassigned=missing_source
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False;response.error=str(exc)[:512]
        return response

    def on_patterns(self,request,response):
        try:
            c=self._memory_context
            if ((request.robot_id,request.instance,request.mode,request.clock_domain,
                 request.clock_epoch,request.map_id,request.map_revision)!=
                    (c.robot_id,c.instance,c.mode,c.clock_domain,c.epoch,c.map_id,c.map_revision)):
                raise ValueError("pattern context mismatch")
            def intervals(values):
                return tuple((v.start_ns,v.end_ns) for v in values)
            epoch_valid=self.check_epoch()
            before=self.writer.status()
            integrity=(epoch_valid and not self.pending and
                       not any(before[k] for k in
                               ("dropped","rejected","capacity","write_errors","pruned","queue_depth")))
            result=analyze(self.path,c,label=request.class_label,taxonomy=request.taxonomy_version,
                model=request.model_id,location_kind=request.location_kind,zone_id=request.zone_id,
                baseline=Window(request.baseline_start_ns,request.baseline_end_ns,intervals(request.baseline_exposure)),
                current=Window(request.current_start_ns,request.current_end_ns,intervals(request.current_exposure)),
                exposure_provider=request.exposure_provider,min_events=request.min_events,
                ratio_threshold=request.ratio_threshold,history_integrity=integrity)
            def encode_stats(value):
                return MemoryWindowStats(distinct_events=value.distinct_events,
                    incomplete_events=value.incomplete_events,observed_duration_ns=value.observed_duration_ns,
                    exposure_ns=value.exposure_ns,completed_starts=value.completed_starts,
                    observed_rate_per_hour=value.observed_rate_per_hour,evidence_ids=list(value.evidence_ids),
                    evidence_truncated=value.evidence_truncated)
            response.baseline=encode_stats(result.baseline)
            response.current=encode_stats(result.current)
            # A concurrent writer change or pending ingestion prevents
            # promoting this snapshot to even a conditional rate advisory.
            after=self.writer.status()
            changed=any(before[k]!=after[k] for k in ("accepted","rejected","capacity",
                "dropped","write_errors","pruned","queue_depth","spatial_accepted"))
            response.advisory=("history_incomplete" if changed else result.advisory)
            response.rate_ratio_available=response.advisory in ("increase","decrease","no_threshold_crossing")
            response.rate_ratio=result.rate_ratio if response.rate_ratio_available else 0.
            response.min_events=request.min_events
            response.ratio_threshold=request.ratio_threshold
            response.uncertainty="not_estimated"
            response.exposure_provider=result.exposure_provider
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False;response.error=str(exc)[:512]
        return response

    def revisit_clocks(self):
        if not self.check_epoch():
            raise ValueError("memory clock epoch invalid")
        return self.get_clock().now().nanoseconds,time.monotonic_ns()

    def on_revisit(self,request,response):
        try:
            c=request_context(request)
            now,steady=self.revisit_clocks()
            proposals=self.revisit_advisor.propose(context=c,evidence_ids=list(request.evidence_ids),
                label=request.class_label,taxonomy=request.taxonomy_version,model=request.model_id,
                location_kind=request.location_kind,now_ns=now,steady_ns=steady,
                lookback_ns=request.lookback_ns,ttl_ms=request.ttl_ms,max_proposals=request.max_proposals,
                recheck_clock=self.revisit_clocks)
            response.proposals=[encode_revisit(p) for p in proposals]
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False;response.error=str(exc)[:512]
        return response

    def on_revisit_accept(self,request,response):
        try:
            c=request_context(request)
            now,steady=self.revisit_clocks()
            proposal=self.revisit_advisor.accept(context=c,proposal_id=request.proposal_id,
                now_ns=now,steady_ns=steady,recheck_clock=self.revisit_clocks)
            # Acknowledgement only: do not publish a goal, command, or fact.
            response.proposal=encode_revisit(proposal)
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False;response.error=str(exc)[:512]
        return response

    def on_status(self,request,response):
        for k,v in self.writer.status().items(): setattr(response,k,v)
        total=0
        for suffix in ("","-wal","-shm"):
            try: total+=Path(str(self.path)+suffix).stat().st_size
            except FileNotFoundError: pass
        response.database_bytes=total
        response.pending_tf=len(self.pending)
        response.epoch_invalid=self.epoch_invalid
        return response

    def destroy_node(self):
        # Do not wait for late TF at shutdown. Flush bounded pending events
        # in their original order, with missing observer if not yet available.
        if not self.epoch_invalid:
            while self.pending:
                value,_=self.pending.popleft()
                if isinstance(value,Enrichment):self.writer.submit_enrichment(value)
                else:self.writer.submit(value,self.observer_at(value))
        self.writer.close()
        super().destroy_node()


def main():
    rclpy.init()
    node=None
    try:
        node=MemoryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=="__main__": main()

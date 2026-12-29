#!/usr/bin/env python3
"""Opt-in ROS metadata history. Callbacks never write to the database."""
from pathlib import Path
import sys
import sqlite3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from audition_msgs.msg import CanonicalAcousticEvent, MemoryEvent
from audition_msgs.srv import QueryMemoryEvents, GetMemoryStatus

# Source invocation and installed executable both supported, no external DB.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory_store import Context, Event, Writer, query_records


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
    return out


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
        # Node parameters are startup-only: prevent context and retention changes
        # from taking effect partially while the writer is live.
        from rcl_interfaces.msg import SetParametersResult
        self._fixed={"database_path","robot_id","mode","clock_domain","clock_epoch",
                     "map_id","map_revision","queue_depth","max_rows","max_sessions",
                     "max_age_s","quota_bytes","use_sim_time"}
        limits=dict(queue_depth=param("queue_depth",128),max_rows=param("max_rows",10000),
                    max_sessions=param("max_sessions",2048),max_age_s=param("max_age_s",2592000),
                    quota_bytes=param("quota_bytes",67108864))
        self.writer=Writer(self.path,self._memory_context,**limits)
        self.add_on_set_parameters_callback(
            lambda params: SetParametersResult(successful=not any(p.name in self._fixed for p in params),
            reason="memory context and limits are startup-only"))
        qos=QoSProfile(depth=20,reliability=ReliabilityPolicy.RELIABLE)
        self.sub=self.create_subscription(CanonicalAcousticEvent,"canonical_events",self.on_event,qos)
        self.query=self.create_service(QueryMemoryEvents,"memory/query_events",self.on_query)
        self.status=self.create_service(GetMemoryStatus,"memory/status",self.on_status)

    def on_event(self,msg):
        self.writer.submit(decode(msg))

    def on_query(self,request,response):
        try:
            rows=query_records(self.path,self._memory_context,after_id=request.after_row_id,
                               limit=request.limit,session=request.scene_session_id,
                               class_label=request.class_label)
            response.records=[encode(row,self._memory_context) for row in rows]
            response.next_after_row_id=rows[-1].row_id if rows else request.after_row_id
            response.success=True
        except (ValueError,sqlite3.Error,OSError) as exc:
            response.success=False
            response.error=str(exc)[:512]
        return response

    def on_status(self,request,response):
        for k,v in self.writer.status().items(): setattr(response,k,v)
        total=0
        for suffix in ("","-wal","-shm"):
            try: total+=Path(str(self.path)+suffix).stat().st_size
            except FileNotFoundError: pass
        response.database_bytes=total
        return response

    def destroy_node(self):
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

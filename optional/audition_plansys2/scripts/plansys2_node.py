#!/usr/bin/env python3
"""Opt-in explicit historical acoustic advisory; no goal/action client."""
import json
from pathlib import Path
import threading
import time
import yaml
import rclpy
from rclpy.node import Node as RosNode
from rclpy.clock import Clock,ClockType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup,ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import SetParametersResult
from std_srvs.srv import Trigger
from plansys2_msgs.msg import Node as PddlNode,Param
from plansys2_msgs.srv import GetDomainName,GetStates,GetNodeDetails,GetProblemInstances,AffectNode,ExistNode
from audition_msgs.srv import AcceptMemoryRevisitProposal
from audition_plansys2.srv import ApplyMemoryRevisitFact
from lease import Context,Evidence,Config,Journal,Bridge,Outcome,PREDICATE,NAMESPACE,MAX_LEASES

CONTEXT_KEYS=("robot_id","instance","mode","clock_domain","clock_epoch","map_id","map_revision")


def context_of(msg):
    return Context(*(getattr(msg,key) for key in CONTEXT_KEYS))


def load_config(path):
    if not Path(path).is_absolute():raise ValueError("explicit absolute config_path required")
    with open(path,encoding="utf-8") as f: cfg=yaml.safe_load(f)
    if not isinstance(cfg,dict) or set(cfg)!={"context","map_frame","planner_domain",
                                            "planner_namespace","classes","zones","lease_ms"}:
        raise ValueError("invalid adapter configuration keys")
    classes={}
    if not isinstance(cfg["classes"],list):raise ValueError("classes must be explicit records")
    for row in cfg["classes"]:
        if not isinstance(row,dict) or set(row)!={"label","taxonomy","model","symbol"}:
            raise ValueError("invalid class mapping record")
        key=(row["label"],row["taxonomy"],row["model"])
        if key in classes:raise ValueError("duplicate class mapping")
        classes[key]=row["symbol"]
    return Config(Context(**cfg["context"]),cfg["map_frame"],cfg["planner_domain"],
                  cfg["planner_namespace"],classes,cfg["zones"],cfg["lease_ms"])


def predicate(fact):
    return PddlNode(node_type=PddlNode.PREDICATE,name=PREDICATE,negate=False,
                    parameters=[Param(name=fact[0],type="acoustic_class"),
                                Param(name=fact[1],type="zone")])


class Gateway:
    def __init__(self,node,config,clients_group,timeout=1.):
        self.config=config;self.pending={};self.timeout=timeout
        if not NAMESPACE.fullmatch(config.context.instance):
            raise ValueError("memory instance must be its exact absolute ROS namespace")
        def client(service,suffix,ns=config.planner_namespace):
            return node.create_client(service,ns.rstrip("/")+"/"+suffix,callback_group=clients_group)
        self.domain=client(GetDomainName,"domain_expert/get_domain_name")
        self.predicates=client(GetStates,"domain_expert/get_domain_predicates")
        self.details=client(GetNodeDetails,"domain_expert/get_domain_predicate_details")
        self.instances=client(GetProblemInstances,"problem_expert/get_problem_instances")
        self.exist=client(ExistNode,"problem_expert/exist_problem_predicate")
        self.adder=client(AffectNode,"problem_expert/add_problem_predicate")
        self.remover=client(AffectNode,"problem_expert/remove_problem_predicate")
        self.memory=client(AcceptMemoryRevisitProposal,"memory/accept_revisit",config.context.instance)

    def _dispatch(self,client,request):
        if not client.wait_for_service(timeout_sec=.2):return None
        return client.call_async(request)

    def _await(self,future):
        signal=threading.Event()
        future.add_done_callback(lambda _:signal.set())
        if not future.done():signal.wait(self.timeout)
        return future.done()

    def _read(self,client,request):
        future=self._dispatch(client,request)
        if future is None:raise RuntimeError("required service unavailable")
        if not self._await(future):
            client.remove_pending_request(future)
            raise TimeoutError("service response unavailable")
        response=future.result()
        if response is None:raise RuntimeError("missing service response")
        return response

    @staticmethod
    def _success(response):
        if not response.success:raise ValueError(response.error_info or "expert rejected read")
        return response

    def validate_domain(self,config):
        name=self._success(self._read(self.domain,GetDomainName.Request())).name
        if name!=config.domain:raise ValueError("planner domain mismatch")
        nodes=self._success(self._read(self.predicates,GetStates.Request())).states
        matches=[n for n in nodes if n.name==PREDICATE]
        if len(matches)!=1 or matches[0].node_type!=PddlNode.PREDICATE or matches[0].negate:
            raise ValueError("reserved predicate missing or incompatible")
        # PlanSys2 4.0 getPredicates() intentionally returns names only;
        # getPredicate(expression) returns the formal typed parameter list.
        details=self._success(self._read(self.details,GetNodeDetails.Request(expression=PREDICATE))).node
        if (details.name!=PREDICATE or details.negate or
                tuple(p.type for p in details.parameters)!=("acoustic_class","zone")):
            raise ValueError("reserved typed predicate missing or incompatible")

    def validate_instances(self,fact):
        items=self._success(self._read(self.instances,GetProblemInstances.Request())).instances
        for name,kind in zip(fact,("acoustic_class","zone")):
            if [p.type for p in items if p.name==name]!=[kind]:
                raise ValueError("required exact typed planner instance missing")

    def accept(self,context,proposal_id):
        request=AcceptMemoryRevisitProposal.Request(proposal_id=proposal_id,
                **{key:getattr(context,key) for key in CONTEXT_KEYS})
        answer=self._read(self.memory,request)
        if not answer.success:raise ValueError(answer.error or "memory acknowledgement rejected")
        p=answer.proposal;loc=p.location
        stamp=loc.header.stamp.sec*1_000_000_000+loc.header.stamp.nanosec
        if stamp!=p.latest_observed_start_ns:
            raise ValueError("observer observation time does not match retained event")
        return Evidence(p.proposal_id,context_of(p),p.class_label,p.taxonomy_version,p.model_id,
            loc.kind,loc.available,loc.provider_id,loc.method,loc.header.frame_id,loc.zone_id,
            loc.zone_status,p.oldest_observed_start_ns,p.latest_observed_start_ns,
            p.issued_context_ns,p.expires_context_ns,p.ttl_ms,tuple(p.evidence_ids))

    def exists(self,fact):
        answer=self._read(self.exist,ExistNode.Request(node=predicate(fact)))
        if answer.error_info:raise ValueError(answer.error_info)
        return answer.exist

    @staticmethod
    def _outcome(future):
        try:
            response=future.result()
            return Outcome.SUCCESS if response.success else Outcome.REJECTED
        except Exception:return Outcome.UNKNOWN

    def _mutate(self,client,fact,operation_id):
        if len(self.pending)>=MAX_LEASES:return Outcome.NOT_SENT
        future=self._dispatch(client,AffectNode.Request(node=predicate(fact)))
        if future is None:return Outcome.NOT_SENT
        if self._await(future):return self._outcome(future)
        # Retain the original future; a client-side timeout does not cancel
        # a remote mutation. Never resubmit it.
        self.pending[operation_id]=(client,future)
        return Outcome.UNKNOWN

    def add(self,fact,operation_id):return self._mutate(self.adder,fact,operation_id)
    def remove(self,fact,operation_id):return self._mutate(self.remover,fact,operation_id)

    def poll(self,operation_id):
        pair=self.pending.get(operation_id)
        if pair is None or not pair[1].done():return Outcome.UNKNOWN
        self.pending.pop(operation_id)
        return self._outcome(pair[1])

    def forget(self,operation_id):
        # Only called after the core proves application (presence under the
        # exclusive writer contract). This drops LOCAL reply tracking; it
        # never claims to retract or cancel a server request.
        pair=self.pending.pop(operation_id,None)
        if pair is not None and not pair[1].done():pair[0].remove_pending_request(pair[1])


class AdvisoryNode(RosNode):
    def __init__(self):
        super().__init__("acoustic_plansys2_advisory")
        path=self.declare_parameter("config_path","").value
        db=self.declare_parameter("journal_path","").value
        enable=self.declare_parameter("enable_writes",False).value
        if not Path(db).is_absolute():raise ValueError("explicit absolute journal_path required")
        config=load_config(path)
        if self.get_parameter("use_sim_time").value!=(config.context.clock_domain=="simulation"):
            raise ValueError("adapter clock must match memory context")
        self._operations=MutuallyExclusiveCallbackGroup()
        self._rpc_callback_group=ReentrantCallbackGroup()
        self._journal=Journal(db,config.binding)
        try:
            gateway=Gateway(self,config,self._rpc_callback_group)
            self._bridge=Bridge(config,self._journal,gateway,
                        lambda:(self.get_clock().now().nanoseconds,time.monotonic_ns()),enabled=enable)
            self.create_service(ApplyMemoryRevisitFact,"memory_plansys2/apply",self._on_apply,
                                callback_group=self._operations)
            self.create_service(Trigger,"memory_plansys2/status",self._on_status,
                                callback_group=self._operations)
            self._timer=self.create_timer(.2,self._tick,callback_group=self._operations,
                                         clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.add_on_set_parameters_callback(lambda params:SetParametersResult(
                successful=False,reason="advisory configuration and clock are startup-only"))
            self._last_report=""
        except Exception:
            self._journal.close()
            raise

    def _on_apply(self,request,response):
        try:result=self._bridge.apply(context_of(request),request.proposal_id,request.confirm_write)
        except ValueError as error:
            response.success=False;response.error=str(error);return response
        response.success=result.success;response.error=result.error
        if result.success:
            response.predicate=PREDICATE
            response.acoustic_class,response.zone=result.fact
            response.expires_context_ns=result.expires_context_ns
        return response

    def _on_status(self,request,response):
        response.success=True
        rows=self._journal.rows()
        response.message=json.dumps({"writes_enabled":self._bridge.enabled,
            "clock_invalid":self._bridge.invalid,"last_error":self._bridge.last_error,
            "leases":[{"class":r.fact[0],"zone":r.fact[1],"state":r.state,
                       "expires_context_ns":r.context_deadline} for r in rows]},sort_keys=True)
        return response

    def _tick(self):
        self._bridge.tick()
        report=self._bridge.last_error
        if report and report!=self._last_report:
            self.get_logger().warning(report)
        self._last_report=report

    def close(self):
        self._journal.close()


def main():
    rclpy.init();node=None
    executor=MultiThreadedExecutor(num_threads=3)
    try:
        node=AdvisoryNode();executor.add_node(node);executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":main()

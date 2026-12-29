"""Bounded, metadata-only revisit advice from explicitly selected retained evidence.

An acceptance consumes an advisory, never authorizes motion. The caller's
selected row IDs are not a proof of completeness or a change in occurrence.
"""
from contextlib import closing
from dataclasses import dataclass
import json
from pathlib import Path
import sqlite3
import time
import uuid

from memory_store import Context, Event, ENDED, text_ok, _location
from spatial import Location, OBSERVER, SOURCE

NS=1_000_000_000
MAX_EVIDENCE=100
MAX_PROPOSALS=16
MAX_PENDING=64
MAX_LOOKBACK=31*86400*NS
MAX_TTL_MS=60000
I64_MAX=(1<<63)-1


@dataclass(frozen=True)
class _Candidate:
    location:Location
    evidence_ids:tuple
    latest_observed_start_ns:int
    oldest_observed_start_ns:int


@dataclass(frozen=True)
class Proposal:
    proposal_id:str
    context:Context
    label:str
    taxonomy:str
    model:str
    location:Location
    evidence_ids:tuple
    latest_observed_start_ns:int
    oldest_observed_start_ns:int
    issued_context_ns:int
    expires_context_ns:int
    ttl_ms:int
    lookback_ns:int

    @property
    def reason(self):
        return "heard_at_observer_pose" if self.location.kind==OBSERVER else "independent_source_position"


class RevisitAdvisor:
    """Single-node bounded cache; no writes, automatic goals or motion authority."""
    def __init__(self,path,context,map_frame,metric_provider=""):
        self.path=Path(path).resolve()
        self.context=context
        self.key=context.key()
        if not text_ok(map_frame) or not text_ok(metric_provider,False):
            raise ValueError("invalid configured revisit frame/provider")
        self.map_frame=map_frame
        self.metric_provider=metric_provider
        self._pending={}
        self._invalid=False
        self._last_context=None
        self._last_steady=None

    @property
    def pending_count(self):
        return len(self._pending)

    def invalidate(self):
        self._pending.clear()
        self._invalid=True

    def _check(self,context,now_ns,steady_ns):
        if context!=self.context:
            raise ValueError("revisit context mismatch")
        if context.clock_domain not in ("ros","simulation"):
            raise ValueError("revisit requires an authoritative ROS/simulation clock")
        if self._invalid:
            raise ValueError("revisit epoch invalid; new context required")
        if (type(now_ns) is not int or not 0<=now_ns<=I64_MAX or
                type(steady_ns) is not int or steady_ns<0):
            raise ValueError("invalid or uninitialized revisit clock")
        if ((self._last_context is not None and now_ns<self._last_context) or
                (self._last_steady is not None and steady_ns<self._last_steady)):
            self.invalidate()
            raise ValueError("revisit clock rollback; new epoch required")
        if now_ns==0:
            raise ValueError("uninitialized revisit clock")
        self._last_context=now_ns
        self._last_steady=steady_ns
        for ident,(p,expires_steady) in list(self._pending.items()):
            if now_ns>=p.expires_context_ns or steady_ns>=expires_steady:
                self._pending.pop(ident)

    def _select(self,ids,label,taxonomy,model,kind,now_ns,lookback_ns):
        # The client supplies row IDs, never SQL, locations, or source poses.
        placeholders=",".join("?" for _ in ids)
        with closing(sqlite3.connect(self.path.as_uri()+"?mode=ro",uri=True,timeout=.10)) as db:
            deadline=time.monotonic()+.20
            db.set_progress_handler(lambda:int(time.monotonic()>deadline),1000)
            rows=db.execute(f"""SELECT e.id,e.payload,e.started,p.payload FROM events e
                LEFT JOIN spatial p ON p.event_row=e.id AND p.kind=?
                WHERE e.context=? AND e.id IN ({placeholders})
                ORDER BY e.id""",(kind,self.key,*ids)).fetchall()
        if tuple(r[0] for r in rows)!=ids:
            raise ValueError("evidence not retained in exactly this context")
        groups={}
        for row,payload,started,spatial in rows:
            event=Event(**json.loads(payload))
            if (event.class_label,event.taxonomy,event.model_id)!=(label,taxonomy,model):
                raise ValueError("incompatible class/taxonomy/model evidence")
            if (not started or event.transition!=ENDED or not event.valid() or
                    not 0<event.observed_start_ns<=event.observed_end_ns<=now_ns or
                    now_ns-event.observed_start_ns>lookback_ns or spatial is None):
                continue
            loc=_location(spatial)
            if (not loc.valid() or loc.kind!=kind or loc.frame!=self.map_frame or
                    loc.stamp_ns!=event.observed_start_ns or
                    loc.zone_status not in ("known","unconfigured")):
                continue
            if kind==OBSERVER and (loc.provider,loc.method)!=("tf2","exact_observed_start"):
                continue
            if kind==SOURCE and (not self.metric_provider or loc.provider!=self.metric_provider):
                continue
            # No nearest-zone fallback. If there is no configured polygon,
            # only exact equal stored coordinates deduplicate.
            key=("zone",loc.zone) if loc.zone else ("coordinate",loc.vector)
            groups.setdefault(key,[]).append((row,event.observed_start_ns,loc))
        result=[]
        for key,items in groups.items():
            representative=max(items,key=lambda item:(item[1],item[0]))
            result.append((_Candidate(representative[2],tuple(i[0] for i in items),
                                      representative[1],min(i[1] for i in items)),key))
        result.sort(key=lambda pair:(-len(pair[0].evidence_ids),-pair[0].latest_observed_start_ns,
                                     pair[1],pair[0].evidence_ids))
        return tuple(c for c,_ in result)

    def propose(self,*,context,evidence_ids,label,taxonomy,model,location_kind,
                now_ns,steady_ns,lookback_ns,ttl_ms,max_proposals,recheck_clock=None):
        self._check(context,now_ns,steady_ns)
        if (not isinstance(evidence_ids,(list,tuple)) or not 1<=len(evidence_ids)<=MAX_EVIDENCE or
                not all(type(i) is int and 0<i<=I64_MAX for i in evidence_ids) or
                not all(text_ok(v) for v in (label,taxonomy,model)) or
                type(location_kind) is not int or location_kind not in (OBSERVER,SOURCE) or
                type(lookback_ns) is not int or not 1<=lookback_ns<=MAX_LOOKBACK or
                type(ttl_ms) is not int or not 1<=ttl_ms<=MAX_TTL_MS or
                type(max_proposals) is not int or not 1<=max_proposals<=MAX_PROPOSALS or
                now_ns+ttl_ms*1_000_000>I64_MAX):
            raise ValueError("invalid bounded revisit request")
        ids=tuple(sorted(set(evidence_ids)))
        selected=self._select(ids,label,taxonomy,model,location_kind,now_ns,lookback_ns)
        if recheck_clock is not None:
            now_ns,steady_ns=recheck_clock()
            self._check(context,now_ns,steady_ns)
        proposals=[]
        ttl_ns=ttl_ms*1_000_000
        if now_ns+ttl_ns>I64_MAX:
            raise ValueError("revisit expiry overflows timestamp")
        selected=tuple(c for c in selected if now_ns-c.oldest_observed_start_ns<=lookback_ns)
        for candidate in selected[:max_proposals]:
            p=Proposal(uuid.uuid4().hex,self.context,label,taxonomy,model,
                       candidate.location,candidate.evidence_ids,candidate.latest_observed_start_ns,
                       candidate.oldest_observed_start_ns,now_ns,now_ns+ttl_ns,ttl_ms,lookback_ns)
            if len(self._pending)>=MAX_PENDING:self._pending.pop(next(iter(self._pending)))
            self._pending[p.proposal_id]=(p,steady_ns+ttl_ns)
            proposals.append(p)
        return tuple(proposals)

    def accept(self,*,context,proposal_id,now_ns,steady_ns,recheck_clock=None):
        self._check(context,now_ns,steady_ns)
        if not isinstance(proposal_id,str) or len(proposal_id)!=32:
            raise ValueError("invalid proposal identity")
        entry=self._pending.pop(proposal_id,None)
        if entry is None:
            raise ValueError("unknown, expired, evicted or consumed proposal")
        p,expires_steady=entry
        # Revalidate the exact retained evidence at acceptance. No stale
        # proposal survives retention or a change to its eligibility.
        selected=self._select(p.evidence_ids,p.label,p.taxonomy,p.model,p.location.kind,
                              now_ns,p.lookback_ns)
        if selected!=(_Candidate(p.location,p.evidence_ids,p.latest_observed_start_ns,
                                 p.oldest_observed_start_ns),):
            raise ValueError("proposal evidence is no longer eligible")
        if recheck_clock is not None:
            now_ns,steady_ns=recheck_clock()
            self._check(context,now_ns,steady_ns)
        if (now_ns>=p.expires_context_ns or steady_ns>=expires_steady or
                now_ns-p.oldest_observed_start_ns>p.lookback_ns):
            raise ValueError("proposal expired during validation")
        return p

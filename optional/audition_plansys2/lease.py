"""Bounded historical fact policy and durable ownership journal (no ROS).
Only an explicitly reserved predicate under exclusive single-writer
configuration can be safely managed with PlanSys2's set semantics.
"""
from dataclasses import dataclass
from enum import Enum
import fcntl
import json
import os
from pathlib import Path
import re
import sqlite3
import stat
from types import MappingProxyType
import uuid

PREDICATE="heard_sound_at"
MAX_LEASES=64
MAX_RECONCILE_PER_TICK=4
APPLICATION_ID=0x41554c53
MAX_NS=(1<<63)-1
SYMBOL=re.compile(r"[a-z][a-z0-9_-]{0,63}\Z")
UUID=re.compile(r"[0-9a-f]{32}\Z")
NAMESPACE=re.compile(r"/(?:[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*)?\Z")


def text_ok(s):
    return isinstance(s,str) and 0<len(s)<=256 and all(ord(c)>=32 for c in s)


def symbol(s):
    return isinstance(s,str) and SYMBOL.fullmatch(s) is not None


@dataclass(frozen=True)
class Context:
    robot_id:str
    instance:str
    mode:str
    clock_domain:str
    clock_epoch:str
    map_id:str
    map_revision:str

    def __post_init__(self):
        if (not all(text_ok(v) for v in vars(self).values()) or
                self.mode not in ("live","replay") or self.clock_domain not in ("ros","simulation")):
            raise ValueError("explicit ROS/simulation memory scope required")


@dataclass(frozen=True)
class Evidence:
    proposal_id:str
    context:Context
    label:str
    taxonomy:str
    model:str
    kind:int
    available:bool
    provider:str
    method:str
    frame:str
    zone:str
    zone_status:str
    oldest_ns:int
    latest_ns:int
    issued_context_ns:int
    expires_context_ns:int
    ttl_ms:int
    evidence_ids:tuple


@dataclass(frozen=True)
class Config:
    context:Context
    frame:str
    domain:str
    planner_namespace:str
    classes:dict
    zones:dict
    lease_ms:int

    def __post_init__(self):
        if (not isinstance(self.context,Context) or not text_ok(self.frame) or not symbol(self.domain)
                or not isinstance(self.planner_namespace,str) or NAMESPACE.fullmatch(self.planner_namespace) is None
                or type(self.lease_ms) is not int or not 1<=self.lease_ms<=60000
                or not 1<=len(self.classes)<=64 or not 1<=len(self.zones)<=256):
            raise ValueError("invalid planner advisory configuration")
        if (any(not isinstance(k,tuple) or len(k)!=3 or not all(text_ok(v) for v in k) or not symbol(v)
                for k,v in self.classes.items()) or any(not text_ok(k) or not symbol(v) for k,v in self.zones.items())):
            raise ValueError("invalid explicit class/zone mapping")
        if len(set(self.zones.values()))!=len(self.zones):
            raise ValueError("ambiguous zone mapping")
        object.__setattr__(self,"classes",MappingProxyType(dict(self.classes)))
        object.__setattr__(self,"zones",MappingProxyType(dict(self.zones)))

    @property
    def binding(self):
        # Context/epoch may legitimately change after restart; retain the
        # stable planner ownership binding so old owned facts can be revoked.
        return json.dumps([self.planner_namespace,self.domain,PREDICATE,
                           ["acoustic_class","zone"]],separators=(",",":"))

    def fact(self,p,proposal_id,now):
        if (not isinstance(p,Evidence) or p.context!=self.context or p.proposal_id!=proposal_id
                or p.kind!=0 or p.available is not True or p.provider!="tf2"
                or p.method!="exact_observed_start" or p.frame!=self.frame or p.zone_status!="known"
                or not all(type(x) is int for x in
                    (p.oldest_ns,p.latest_ns,p.issued_context_ns,p.expires_context_ns,p.ttl_ms))
                or not 0<p.oldest_ns<=p.latest_ns<=p.issued_context_ns<=now<p.expires_context_ns<=MAX_NS
                or not 1<=p.ttl_ms<=60000
                or p.expires_context_ns-p.issued_context_ns!=p.ttl_ms*1_000_000
                or not 1<=len(p.evidence_ids)<=100
                or any(type(x) is not int or not 0<x<=MAX_NS for x in p.evidence_ids)
                or len(set(p.evidence_ids))!=len(p.evidence_ids)):
            raise ValueError("unverified or expired historical observer proposal")
        try:return self.classes[(p.label,p.taxonomy,p.model)],self.zones[p.zone]
        except KeyError as error:raise ValueError("class or zone not explicitly mapped") from error


class Outcome(Enum):
    SUCCESS="success"
    REJECTED="rejected"  # acknowledged negative server response
    NOT_SENT="not_sent"  # definite absence of dispatch
    UNKNOWN="unknown"    # may have been applied; never blindly retry


@dataclass(frozen=True)
class Row:
    fact:tuple
    state:str
    op:str
    context_deadline:int
    steady_deadline:int


class Journal:
    """Private, bounded SQLite journal. Never discard uncertain RPC state."""
    def __init__(self,path,binding):
        self.path=Path(path).absolute()
        self.db=None;self.lock=None
        try:
            d=self.path.parent
            if not d.is_dir() or d.is_symlink() or d.stat().st_uid!=os.getuid() or d.stat().st_mode&0o077:
                raise ValueError("journal directory must be owner-only")
            self.lock=self._open_private(Path(str(self.path)+".lock"))
            fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            fd=self._open_private(self.path);os.close(fd)
            self.db=sqlite3.connect(self.path,timeout=.10,check_same_thread=False)
            application_id=self.db.execute("PRAGMA application_id").fetchone()[0]
            schema={name for name, in self.db.execute(
                "SELECT name FROM sqlite_master WHERE name NOT LIKE 'sqlite_%'")}
            if not (application_id==APPLICATION_ID and schema=={"binding","leases"} or
                    application_id==0 and not schema):
                raise ValueError("not an acoustic advisory journal")
            self.db.execute("PRAGMA journal_mode=DELETE")
            self.db.execute("PRAGMA synchronous=FULL")
            with self.db:
                self.db.execute(f"PRAGMA application_id={APPLICATION_ID}")
                self.db.execute("CREATE TABLE IF NOT EXISTS binding(value TEXT PRIMARY KEY)")
                rows=self.db.execute("SELECT value FROM binding").fetchall()
                if not rows:self.db.execute("INSERT INTO binding VALUES(?)",(binding,))
                elif rows!=[(binding,)]:raise ValueError("journal bound to a different planner/domain")
                self.db.execute("""CREATE TABLE IF NOT EXISTS leases(
                    class TEXT NOT NULL, zone TEXT NOT NULL, state TEXT NOT NULL,
                    op TEXT NOT NULL, context_deadline INTEGER NOT NULL, steady_deadline INTEGER NOT NULL,
                    PRIMARY KEY(class,zone))""")
        except Exception:
            self.close()
            raise

    @staticmethod
    def _open_private(p):
        fd=os.open(p,os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
        st=os.fstat(fd)
        if not stat.S_ISREG(st.st_mode) or st.st_uid!=os.getuid() or st.st_mode&0o077 or st.st_nlink!=1:
            os.close(fd);raise ValueError("journal file must be private and regular")
        return fd

    def close(self):
        if self.db is not None:self.db.close();self.db=None
        if self.lock is not None:os.close(self.lock);self.lock=None

    def rows(self):
        return [Row((a,b),state,op,cd,sd) for a,b,state,op,cd,sd in self.db.execute(
            "SELECT class,zone,state,op,context_deadline,steady_deadline FROM leases ORDER BY class,zone")]

    def insert(self,row):
        with self.db:
            if self.db.execute("SELECT COUNT(*) FROM leases").fetchone()[0]>=MAX_LEASES:
                raise ValueError("lease journal capacity reached")
            self.db.execute("INSERT INTO leases VALUES(?,?,?,?,?,?)",(*row.fact,row.state,row.op,
                                                    row.context_deadline,row.steady_deadline))

    def change(self,fact,state,op=""):
        with self.db:
            n=self.db.execute("UPDATE leases SET state=?,op=? WHERE class=? AND zone=?",
                              (state,op,*fact)).rowcount
            if n!=1:raise ValueError("missing owned journal entry")

    def drop(self,fact):
        with self.db:self.db.execute("DELETE FROM leases WHERE class=? AND zone=?",fact)


@dataclass(frozen=True)
class Result:
    success:bool
    error:str=""
    fact:tuple=()
    expires_context_ns:int=0


class Bridge:
    """Single serialized operation authority. Gateway methods use real
    services in production; definite and unknown transport outcomes differ.
    """
    def __init__(self,config,journal,gateway,clock,*,enabled=False):
        self.config=config;self.journal=journal;self.gateway=gateway;self.clock=clock
        self.enabled=enabled is True
        self.last=None;self.invalid=False;self.last_error="";self._cursor=None
        # Monotonic deadlines cannot be restored across restart. Revoke,
        # never restore; persist intent state transitions before RPC.
        if self.enabled:
            for row in self.journal.rows():
                if row.state=="active":self.journal.change(row.fact,"revoking")
                elif row.state=="adding":self.journal.change(row.fact,"uncertain_add",row.op)
                elif row.state=="removing":self.journal.change(row.fact,"uncertain_remove",row.op)

    def _clocks(self):
        now,steady=self.clock()
        if (type(now) is not int or type(steady) is not int or not 0<=now<=MAX_NS or
                not 0<=steady<=MAX_NS):
            self.invalid=True;return None
        if self.last is not None and (now<self.last[0] or steady<self.last[1]):
            self.invalid=True
        if now>0:self.last=(now,steady)
        return (now,steady) if now>0 and not self.invalid else None

    def apply(self,context,proposal_id,confirm):
        if not self.enabled or confirm is not True:return Result(False,"explicit writes and confirmation required")
        if context!=self.config.context or not isinstance(proposal_id,str) or UUID.fullmatch(proposal_id) is None:
            return Result(False,"scope or proposal ID mismatch")
        try:
            self.tick()
            if self.invalid or self._clocks() is None:raise ValueError("clock epoch invalid or uninitialized")
            rows=self.journal.rows()
            t=self._clocks()
            if t is None:raise ValueError("invalid clock before lease admission")
            if any(r.state=="active" and (t[0]>=r.context_deadline or t[1]>=r.steady_deadline) for r in rows):
                raise ValueError("expired prior lease; reconcile before new advice")
            if len(rows)>=MAX_LEASES:raise ValueError("lease journal capacity reached")
            if any(r.state!="active" for r in rows):
                raise ValueError("unresolved prior lease; reconcile before new advice")
            self.gateway.validate_domain(self.config)
            p=self.gateway.accept(context,proposal_id)
            t=self._clocks()
            if t is None:raise ValueError("invalid clock after acknowledgement")
            fact=self.config.fact(p,proposal_id,t[0])
            self.gateway.validate_instances(fact)
            if any(r.fact==fact for r in self.journal.rows()) or self.gateway.exists(fact):
                raise ValueError("fact already exists; no ownership claimed or refreshed")
            t=self._clocks()
            if t is None:raise ValueError("invalid clock before write")
            self.config.fact(p,proposal_id,t[0])
            sd=min(MAX_NS,t[1]+min(self.config.lease_ms,p.ttl_ms)*1_000_000)
            cd=min(p.expires_context_ns,t[0]+min(self.config.lease_ms,p.ttl_ms)*1_000_000)
            op=uuid.uuid4().hex
            self.journal.insert(Row(fact,"adding",op,cd,sd))
            try:outcome=self.gateway.add(fact,op)
            except Exception:outcome=Outcome.UNKNOWN
            if outcome==Outcome.SUCCESS:
                self.journal.change(fact,"active")
                try:
                    present=self.gateway.exists(fact)
                    t=self._clocks()
                    if present and t is not None and t[0]<cd and t[1]<sd:
                        return Result(True,"",fact,cd)
                except Exception:
                    pass
                self.journal.change(fact,"revoking");self.tick()
                raise ValueError("added fact expired or could not be verified")
            if outcome in (Outcome.REJECTED,Outcome.NOT_SENT):
                self.journal.change(fact,"rejected")
                if not self.gateway.exists(fact):self.journal.drop(fact)
                raise ValueError("add explicitly rejected or not sent")
            self.journal.change(fact,"uncertain_add",op)
            raise ValueError("add outcome unknown; durable reconciliation required")
        except Exception as error:
            self.last_error=str(error);return Result(False,self.last_error)

    def _revoke(self,row):
        # Acknowledged ownership or observed application of an uncertain
        # add with prior absence under the exclusive writer contract.
        if not self.gateway.exists(row.fact):
            self.journal.drop(row.fact);return
        self.gateway.validate_instances(row.fact)
        op=uuid.uuid4().hex
        self.journal.change(row.fact,"removing",op)
        try:result=self.gateway.remove(row.fact,op)
        except Exception:result=Outcome.UNKNOWN
        if result==Outcome.SUCCESS:
            self.journal.change(row.fact,"removed_ack")
            self._confirm_removed(row.fact)
        elif result in (Outcome.REJECTED,Outcome.NOT_SENT):
            self.journal.change(row.fact,"revoking")
        else:self.journal.change(row.fact,"uncertain_remove",op)

    def _confirm_removed(self,fact):
        if not self.gateway.exists(fact):self.journal.drop(fact)
        else:self.journal.change(fact,"conflict")

    def tick(self):
        t=self._clocks()
        if not self.enabled:return
        rows=[r for r in self.journal.rows() if r.state!="conflict" and
              (r.state!="active" or t is None or t[0]>=r.context_deadline or t[1]>=r.steady_deadline)]
        if not rows:return
        # Bounded fair sweep, so a single stale/unknown RPC cannot starve
        # the next owned lease or monopolize the ROS callback executor.
        if self._cursor is not None:
            rows=[r for r in rows if r.fact>self._cursor]+[r for r in rows if r.fact<=self._cursor]
        rows=rows[:MAX_RECONCILE_PER_TICK]
        self._cursor=rows[-1].fact
        try:self.gateway.validate_domain(self.config)
        except Exception as error:self.last_error=str(error);return
        for r in rows:
            try:
                if r.state=="active" and (t is None or t[0]>=r.context_deadline or t[1]>=r.steady_deadline):
                    self.journal.change(r.fact,"revoking");self._revoke(r)
                elif r.state=="revoking":self._revoke(r)
                elif r.state in ("adding","uncertain_add"):
                    late=self.gateway.poll(r.op)
                    if late in (Outcome.REJECTED,Outcome.NOT_SENT):
                        self.journal.change(r.fact,"rejected")
                        if self.gateway.exists(r.fact):self.journal.change(r.fact,"conflict")
                        else:self.journal.drop(r.fact)
                    elif late==Outcome.SUCCESS:
                        self.journal.change(r.fact,"revoking");self._revoke(r)
                    elif self.gateway.exists(r.fact):
                        self.journal.change(r.fact,"revoking")
                        self.gateway.forget(r.op)
                        self._revoke(r)
                    # Absent and unknown: retain the tombstone indefinitely.
                elif r.state in ("removing","uncertain_remove"):
                    late=self.gateway.poll(r.op)
                    if late==Outcome.SUCCESS:
                        self.journal.change(r.fact,"removed_ack")
                        self._confirm_removed(r.fact)
                    elif late in (Outcome.REJECTED,Outcome.NOT_SENT):
                        self.journal.change(r.fact,"revoking")
                    # Unknown even if absent: no re-add until resolved.
                elif r.state=="removed_ack":self._confirm_removed(r.fact)
                elif r.state=="rejected":
                    if not self.gateway.exists(r.fact):self.journal.drop(r.fact)
                    else:self.journal.change(r.fact,"conflict")
            except Exception as error:self.last_error=str(error)

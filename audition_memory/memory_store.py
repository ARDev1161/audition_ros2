"""Bounded, metadata-only acoustic event history. No ROS or audio dependency."""
from dataclasses import asdict, dataclass
from contextlib import closing
import json
import math
import os
import stat
from pathlib import Path
import queue
import sqlite3
import threading
import time
from spatial import Location, OBSERVER, BEARING, SOURCE

STARTED, UPDATED, ENDED, CANCELLED = range(4)
U64_MAX = (1 << 64) - 1
MAX_PAGE = 100


def text_ok(value, required=True):
    if not isinstance(value,str) or len(value)>512 or "\x00" in value:
        return False
    try:
        return len(value.encode("utf-8"))<=512 and (not required or bool(value.strip()))
    except UnicodeError:
        return False


def uint_ok(value):
    return type(value) is int and 0 <= value <= U64_MAX


@dataclass(frozen=True)
class Context:
    robot_id: str
    instance: str
    mode: str
    clock_domain: str
    epoch: str
    map_id: str
    map_revision: str

    def key(self):
        if (not all(text_ok(v) for v in asdict(self).values()) or
                self.mode not in ("live","replay") or
                self.clock_domain not in ("ros","system","simulation","external")):
            raise ValueError("explicit valid robot/instance/mode/clock/epoch/map context required")
        return json.dumps(asdict(self),sort_keys=True,separators=(",",":"))


@dataclass(frozen=True)
class Event:
    session: str
    sequence: int
    event_id: str
    source_id: str
    source_generation: int
    class_label: str
    taxonomy: str
    model_id: str
    frame: str
    stamp_ns: int
    observed_start_ns: int
    observed_end_ns: int
    transition: int
    score_kind: int
    score: float
    reason: str

    def valid(self):
        return (all(text_ok(v) for v in (self.session,self.event_id,self.source_id,
                    self.class_label,self.taxonomy,self.model_id,self.frame)) and
                text_ok(self.reason,False) and uint_ok(self.sequence) and self.sequence>0 and
                uint_ok(self.source_generation) and
                all(type(v) is int and -(1<<63) <= v < (1<<63) for v in
                    (self.stamp_ns,self.observed_start_ns,self.observed_end_ns)) and
                self.observed_start_ns <= self.observed_end_ns and
                self.transition in (STARTED,UPDATED,ENDED,CANCELLED) and
                self.score_kind in (0,1) and isinstance(self.score,(int,float)) and
                math.isfinite(self.score) and (self.score_kind==0 or 0<=self.score<=1))

    def identity(self):
        return (self.source_id,self.source_generation,self.class_label,self.taxonomy,
                self.model_id,self.score_kind,self.frame)


@dataclass(frozen=True)
class Record:
    row_id: int
    event: Event
    started_seen: bool
    first_ingest_ns: int
    last_ingest_ns: int
    observer: Location | None = None
    bearing: Location | None = None
    source: Location | None = None


def _location(payload):
    if payload is None:return None
    data=json.loads(payload)
    for key in ("vector","origin","orientation","covariance"):data[key]=tuple(data[key])
    return Location(**data)


def query_records(path, context, *, after_id=0, limit=MAX_PAGE, session="", class_label="",
                  heard_in_zone="", source_in_zone=""):
    if type(after_id) is not int or not 0<=after_id<(1<<63) or not 1<=limit<=MAX_PAGE:
        raise ValueError("invalid page")
    if not all(text_ok(v,False) for v in (session,class_label,heard_in_zone,source_in_zone)):
        raise ValueError("invalid filter")
    with closing(sqlite3.connect(Path(path).resolve().as_uri()+"?mode=ro", uri=True, timeout=.25)) as db:
        rows=db.execute("""SELECT e.id,e.payload,e.started,e.first_ingest,e.last_ingest,
            o.payload,b.payload,s.payload FROM events e
            LEFT JOIN spatial o ON o.event_row=e.id AND o.kind=0
            LEFT JOIN spatial b ON b.event_row=e.id AND b.kind=1
            LEFT JOIN spatial s ON s.event_row=e.id AND s.kind=2
            WHERE e.context=? AND e.id>? AND (?='' OR e.session=?) AND (?='' OR e.label=?)
            AND (?='' OR o.zone=?) AND (?='' OR s.zone=?)
            ORDER BY e.id LIMIT ?""",(context.key(),after_id,session,session,class_label,class_label,
                  heard_in_zone,heard_in_zone,source_in_zone,source_in_zone,limit)).fetchall()
    return [Record(r[0],Event(**json.loads(r[1])),bool(r[2]),r[3],r[4],
                   _location(r[5]),_location(r[6]),_location(r[7])) for r in rows]


def place_summary(path,context,class_label=""):
    if not text_ok(class_label,False):raise ValueError("invalid class filter")
    with closing(sqlite3.connect(Path(path).resolve().as_uri()+"?mode=ro",uri=True,timeout=.25)) as db:
        db.execute("BEGIN")
        total=db.execute("SELECT count(*) FROM events WHERE context=? AND (?='' OR label=?)",
                         (context.key(),class_label,class_label)).fetchone()[0]
        rows=db.execute("""SELECT p.kind,p.zone,count(*) FROM spatial p JOIN events e ON p.event_row=e.id
            WHERE e.context=? AND (?='' OR e.label=?) AND p.kind IN (0,2) AND p.zone<>''
            GROUP BY p.kind,p.zone LIMIT 513""",(context.key(),class_label,class_label)).fetchall()
    if len(rows)>512:raise ValueError("too many historical zone groups")
    counts={};assigned={OBSERVER:0,SOURCE:0}
    for kind,zone,count in rows:
        counts.setdefault(zone,[0,0])[int(kind==SOURCE)]=count;assigned[kind]+=count
    return total,counts,total-assigned[OBSERVER],total-assigned[SOURCE]


@dataclass(frozen=True)
class Enrichment:
    context_key:str
    session:str
    event_id:str
    source_id:str
    source_generation:int
    location:Location

    def valid(self):
        return (all(text_ok(v) for v in (self.session,self.event_id,self.source_id)) and
                uint_ok(self.source_generation) and isinstance(self.location,Location) and
                self.location.kind in (BEARING,SOURCE) and self.location.valid())


class Store:
    """One writer connection; independent read snapshot per bounded query."""
    def __init__(self,path,context,*,max_rows=10000,max_sessions=2048,max_age_s=30*86400,
                 quota_bytes=64*1024*1024,spatial_signature=None):
        if not (1<=max_rows<=1000000 and 1<=max_sessions<=100000 and
                1<=max_age_s<=3650*86400 and 1024*1024<=quota_bytes<=4*1024**3):
            raise ValueError("invalid retention limits")
        self.path=Path(path).resolve()
        self.context=context
        self.key=context.key()
        self.max_rows=max_rows
        self.max_sessions=max_sessions
        self.max_age_ns=int(max_age_s*1e9)
        self.quota_bytes=quota_bytes
        self.pruned=0
        try:
            fd=os.open(self.path,os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600)
            os.close(fd)
        except FileExistsError:
            pass
        # New databases are owner-only; never silently relax an existing file.
        mode=self.path.stat().st_mode
        if not stat.S_ISREG(mode) or mode & 0o077:
            raise ValueError("database must be a regular, owner-only file (chmod 600)")
        self.db=sqlite3.connect(self.path,timeout=.5,isolation_level=None)
        try:
            version=self.db.execute("PRAGMA user_version").fetchone()[0]
            if version not in (0,1,2):
                raise ValueError("unsupported memory schema version")
            self.db.execute("PRAGMA journal_mode=WAL")
            self.db.execute("PRAGMA synchronous=FULL")
            self.db.execute("PRAGMA foreign_keys=ON")
            # Leave half the configured quota for WAL/sidecar overhead.
            page_size=self.db.execute("PRAGMA page_size").fetchone()[0]
            self.db.execute(f"PRAGMA max_page_count={quota_bytes//2//page_size}")
            self.db.execute("PRAGMA wal_autocheckpoint=32")
            self.db.execute("PRAGMA journal_size_limit=131072")
            if version==0:
                self.db.executescript("""
                    BEGIN IMMEDIATE;
                    CREATE TABLE streams(
                        context TEXT NOT NULL, session TEXT NOT NULL,
                        cursor TEXT NOT NULL, PRIMARY KEY(context,session));
                    CREATE TABLE events(
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        context TEXT NOT NULL, session TEXT NOT NULL,
                        event_id TEXT NOT NULL, label TEXT NOT NULL,
                        payload TEXT NOT NULL, started INTEGER NOT NULL,
                        transition INTEGER NOT NULL,
                        first_ingest INTEGER NOT NULL,last_ingest INTEGER NOT NULL,
                        UNIQUE(context,session,event_id),
                        FOREIGN KEY(context,session) REFERENCES streams(context,session));
                    CREATE INDEX events_query ON events(context,id);
                    CREATE INDEX events_retention ON events(context,last_ingest);
                    PRAGMA user_version=1;
                    COMMIT;
                """)
            if version in (0,1):
                self.db.executescript("""
                    BEGIN IMMEDIATE;
                    CREATE TABLE spatial(
                        event_row INTEGER NOT NULL, kind INTEGER NOT NULL, zone TEXT NOT NULL,
                        payload TEXT NOT NULL, PRIMARY KEY(event_row,kind),
                        FOREIGN KEY(event_row) REFERENCES events(id) ON DELETE CASCADE);
                    CREATE INDEX spatial_zone ON spatial(kind,zone,event_row);
                    CREATE TABLE spatial_context(context TEXT PRIMARY KEY, signature TEXT NOT NULL);
                    PRAGMA user_version=2;
                    COMMIT;
                """)
            if spatial_signature is not None:
                self.db.execute("BEGIN IMMEDIATE")
                self.db.execute("INSERT OR IGNORE INTO spatial_context VALUES(?,?)",(self.key,spatial_signature))
                old=self.db.execute("SELECT signature FROM spatial_context WHERE context=?",(self.key,)).fetchone()[0]
                if old!=spatial_signature:
                    raise ValueError("spatial config changed without a new map revision/context")
                self.db.execute("COMMIT")
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.db is not None:
            self.db.close()
            self.db=None

    def physical_bytes(self):
        total=0
        for suffix in ("","-wal","-shm"):
            try: total+=Path(str(self.path)+suffix).stat().st_size
            except FileNotFoundError: pass
        return total

    def query(self,**kwargs):
        return query_records(self.path,self.context,**kwargs)

    def _prune_age(self,now):
        return self.db.execute("DELETE FROM events WHERE context=? AND last_ingest<?",
                              (self.key,now-self.max_age_ns)).rowcount

    def housekeeping(self):
        self.db.execute("BEGIN IMMEDIATE")
        try:
            pruned=self._prune_age(time.time_ns())
            self.db.execute("COMMIT")
            self.pruned+=pruned
        except BaseException:
            self.db.execute("ROLLBACK")
            raise
        self.db.execute("PRAGMA wal_checkpoint(PASSIVE)")

    def _insert_location(self,row,location):
        return self.db.execute("INSERT OR IGNORE INTO spatial VALUES(?,?,?,?)",
            (row,location.kind,location.zone,json.dumps(asdict(location)))).rowcount

    def attach(self,evidence):
        if not isinstance(evidence,Enrichment) or not evidence.valid() or evidence.context_key!=self.key:
            return "spatial_rejected"
        if self.physical_bytes()>=self.quota_bytes:return "capacity"
        self.db.execute("BEGIN IMMEDIATE")
        try:
            row=self.db.execute("SELECT id,payload FROM events WHERE context=? AND session=? AND event_id=?",
                (self.key,evidence.session,evidence.event_id)).fetchone()
            if row is None:
                self.db.execute("ROLLBACK");return "spatial_rejected"
            event=Event(**json.loads(row[1]))
            if (event.source_id!=evidence.source_id or event.source_generation!=evidence.source_generation or
                    event.observed_start_ns!=evidence.location.stamp_ns):
                self.db.execute("ROLLBACK");return "spatial_rejected"
            count=self._insert_location(row[0],evidence.location)
            self.db.execute("COMMIT")
            return "spatial_accepted" if count else "spatial_duplicate"
        except BaseException:
            if self.db.in_transaction:self.db.execute("ROLLBACK")
            raise

    def admit(self,event,observer=None):
        if (not isinstance(event,Event) or not event.valid() or
                (observer is not None and (not isinstance(observer,Location) or
                 observer.kind!=OBSERVER or not observer.valid() or observer.stamp_ns!=event.observed_start_ns))):
            return "rejected"
        if self.physical_bytes()>=self.quota_bytes:
            self.db.execute("PRAGMA wal_checkpoint(TRUNCATE)")
            if self.physical_bytes()>=self.quota_bytes:
                return "capacity"
        seq=f"{event.sequence:020d}" # full uint64, lexical order
        now=time.time_ns()
        self.db.execute("BEGIN IMMEDIATE")
        try:
            cursor=self.db.execute("SELECT cursor FROM streams WHERE context=? AND session=?",
                                   (self.key,event.session)).fetchone()
            if cursor is not None and seq<=cursor[0]:
                self.db.execute("ROLLBACK")
                return "duplicate"
            old=self.db.execute("""SELECT id,payload,started,first_ingest FROM events
                WHERE context=? AND session=? AND event_id=?""",
                (self.key,event.session,event.event_id)).fetchone()
            if old:
                previous=Event(**json.loads(old[1]))
                if (previous.transition>=ENDED or event.transition==STARTED or
                        previous.identity()!=event.identity() or
                        event.observed_start_ns!=previous.observed_start_ns or
                        event.observed_end_ns<previous.observed_end_ns):
                    self.db.execute("ROLLBACK")
                    return "rejected"
            if cursor is None:
                if self.db.execute("SELECT count(*) FROM streams").fetchone()[0]>=self.max_sessions:
                    self.db.execute("ROLLBACK")
                    return "capacity"
                self.db.execute("INSERT INTO streams VALUES(?,?,?)",(self.key,event.session,seq))
            pruned=0
            if old is None:
                pruned+=self._prune_age(now)
                count=self.db.execute("SELECT count(*) FROM events").fetchone()[0]
                if count>=self.max_rows:
                    # Evict only completed events in this context. Do not
                    # silently convert an open event to a completed event.
                    pruned+=self.db.execute("""DELETE FROM events WHERE id IN
                        (SELECT id FROM events WHERE context=? AND transition>=? ORDER BY id LIMIT ?)""",
                        (self.key,ENDED,count-self.max_rows+1)).rowcount
                    if self.db.execute("SELECT count(*) FROM events").fetchone()[0]>=self.max_rows:
                        self.db.execute("ROLLBACK")
                        return "capacity"
                inserted=self.db.execute("""INSERT INTO events(context,session,event_id,label,payload,
                    started,transition,first_ingest,last_ingest) VALUES(?,?,?,?,?,?,?,?,?)""",
                    (self.key,event.session,event.event_id,event.class_label,json.dumps(asdict(event)),
                    int(event.transition==STARTED),event.transition,now,now))
                row_id=inserted.lastrowid
            else:
                self.db.execute("UPDATE events SET payload=?,transition=?,last_ingest=? WHERE id=?",
                               (json.dumps(asdict(event)),event.transition,now,old[0]))
                row_id=old[0]
            if observer is not None:self._insert_location(row_id,observer)
            self.db.execute("UPDATE streams SET cursor=? WHERE context=? AND session=?",
                            (seq,self.key,event.session))
            self.db.execute("COMMIT")
            self.pruned+=pruned
            return "accepted"
        except BaseException:
            if self.db.in_transaction: self.db.execute("ROLLBACK")
            raise


class Writer:
    """Bounded admission queue; callbacks never wait for SQLite or worker."""
    def __init__(self,path,context,*,queue_depth=128,**limits):
        if not 1<=queue_depth<=4096:
            raise ValueError("invalid queue depth")
        self.path=Path(path)
        self.context=context
        self._q=queue.Queue(queue_depth)
        self._lock=threading.Lock()
        self._ready=threading.Event()
        self._closed=threading.Event()
        self._counts=dict(accepted=0,rejected=0,duplicate=0,capacity=0,dropped=0,
                          write_errors=0,pruned=0,spatial_accepted=0,spatial_rejected=0,spatial_duplicate=0)
        self._error=""
        self._thread=threading.Thread(target=self._run,args=(limits,),daemon=False)
        self._thread.start()
        self._ready.wait()
        if self._error:
            self._thread.join()
            raise RuntimeError(self._error)

    def count(self,name,count=1):
        with self._lock:self._counts[name]+=count

    def submit(self,event,observer=None):
        # Validate the bounded copy first: malformed oversized payloads never
        # occupy queue slots. No database I/O under this lock.
        with self._lock:
            if self._closed.is_set():
                self._counts["dropped"]+=1
                return False
            if not isinstance(event,Event) or not event.valid():
                self._counts["rejected"]+=1
                return False
            try:
                self._q.put_nowait((event,observer))
                return True
            except queue.Full:
                self._counts["dropped"]+=1
                return False

    def submit_enrichment(self,evidence):
        with self._lock:
            if self._closed.is_set():
                self._counts["dropped"]+=1;return False
            if not isinstance(evidence,Enrichment) or not evidence.valid():
                self._counts["spatial_rejected"]+=1;return False
            try:self._q.put_nowait(evidence);return True
            except queue.Full:self._counts["dropped"]+=1;return False

    def _run(self,limits):
        try:
            store=Store(self.path,self.context,**limits)
        except Exception as exc:
            self._error=str(exc)
            self._ready.set()
            return
        self._ready.set()
        next_cleanup=time.monotonic()
        try:
            while not self._closed.is_set() or not self._q.empty():
                try: event=self._q.get(timeout=.1)
                except queue.Empty: event=None
                try:
                    outcome=(store.attach(event) if isinstance(event,Enrichment) else store.admit(*event)) if event is not None else None
                    with self._lock:
                        if outcome: self._counts[outcome]+=1
                    if time.monotonic()>=next_cleanup:
                        store.housekeeping()
                        next_cleanup=time.monotonic()+10.
                    with self._lock:
                        self._counts["pruned"]=store.pruned
                except (sqlite3.Error,OSError) as exc:
                    with self._lock:
                        self._counts["write_errors"]+=1
                        self._error=str(exc)[:512]
        finally:
            store.close()

    def status(self):
        with self._lock:
            return dict(self._counts,queue_depth=self._q.qsize(),last_error=self._error)

    def close(self):
        with self._lock: self._closed.set()
        self._thread.join()

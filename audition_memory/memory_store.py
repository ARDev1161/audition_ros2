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


def query_records(path, context, *, after_id=0, limit=MAX_PAGE, session="", class_label=""):
    if type(after_id) is not int or not 0<=after_id<(1<<63) or not 1<=limit<=MAX_PAGE:
        raise ValueError("invalid page")
    if not text_ok(session,False) or not text_ok(class_label,False):
        raise ValueError("invalid filter")
    with closing(sqlite3.connect(Path(path).resolve().as_uri()+"?mode=ro", uri=True, timeout=.25)) as db:
        rows=db.execute("""SELECT id,payload,started,first_ingest,last_ingest FROM events
            WHERE context=? AND id>? AND (?='' OR session=?) AND (?='' OR label=?)
            ORDER BY id LIMIT ?""",(context.key(),after_id,session,session,class_label,class_label,limit)).fetchall()
    return [Record(r[0],Event(**json.loads(r[1])),bool(r[2]),r[3],r[4]) for r in rows]


class Store:
    """One writer connection; independent read snapshot per bounded query."""
    def __init__(self,path,context,*,max_rows=10000,max_sessions=2048,max_age_s=30*86400,
                 quota_bytes=64*1024*1024):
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
            if version not in (0,1):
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

    def admit(self,event):
        if not isinstance(event,Event) or not event.valid():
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
                self.db.execute("""INSERT INTO events(context,session,event_id,label,payload,
                    started,transition,first_ingest,last_ingest) VALUES(?,?,?,?,?,?,?,?,?)""",
                    (self.key,event.session,event.event_id,event.class_label,json.dumps(asdict(event)),
                    int(event.transition==STARTED),event.transition,now,now))
            else:
                self.db.execute("UPDATE events SET payload=?,transition=?,last_ingest=? WHERE id=?",
                               (json.dumps(asdict(event)),event.transition,now,old[0]))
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
                          write_errors=0,pruned=0)
        self._error=""
        self._thread=threading.Thread(target=self._run,args=(limits,),daemon=False)
        self._thread.start()
        self._ready.wait()
        if self._error:
            self._thread.join()
            raise RuntimeError(self._error)

    def submit(self,event):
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
                self._q.put_nowait(event)
                return True
            except queue.Full:
                self._counts["dropped"]+=1
                return False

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
                    outcome=store.admit(event) if event is not None else None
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

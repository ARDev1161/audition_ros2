"""Read-only acoustic event statistics; no ROS, actuation or learned inference.

Rates are conditional on explicitly supplied observation exposure, not elapsed
wall time. The input exposure is caller-reported metadata, not authenticated
sensor coverage. All statistics describe retained event records.
"""
from dataclasses import dataclass
from contextlib import closing
from pathlib import Path
import json
import math
import sqlite3
import time

from memory_store import Event, ENDED, text_ok
from spatial import OBSERVER, SOURCE

NS=1_000_000_000
MAX_WINDOW=31*86400*NS
MAX_CANDIDATES=4096
MAX_EXPOSURES=64
MAX_EVIDENCE=100
ALL_LOCATIONS=255


def _int64(value):
    return type(value) is int and -(1<<63)<=value<(1<<63)


@dataclass(frozen=True)
class Window:
    start_ns:int
    end_ns:int
    exposure:tuple=()

    def merged_exposure(self):
        if (not _int64(self.start_ns) or not _int64(self.end_ns) or
                not 0<self.end_ns-self.start_ns<=MAX_WINDOW or
                len(self.exposure)>MAX_EXPOSURES):
            raise ValueError("invalid bounded half-open window")
        for interval in self.exposure:
            if (len(interval)!=2 or not all(_int64(v) for v in interval) or
                not self.start_ns<=interval[0]<interval[1]<=self.end_ns):
                raise ValueError("exposure must be within its window")
        merged=[]
        for begin,end in sorted(self.exposure):
            if merged and begin<=merged[-1][1]:
                merged[-1]=(merged[-1][0],max(end,merged[-1][1]))
            else:merged.append((begin,end))
        return tuple(merged)


@dataclass(frozen=True)
class WindowStats:
    distinct_events:int=0
    incomplete_events:int=0
    observed_duration_ns:int=0
    exposure_ns:int=0
    completed_starts:int=0
    observed_rate_per_hour:float=0.
    evidence_ids:tuple=()
    evidence_truncated:bool=False


@dataclass(frozen=True)
class PatternResult:
    baseline:WindowStats
    current:WindowStats
    advisory:str
    rate_ratio:float=0.
    exposure_provider:str=""


def _stats(rows,window,exposure):
    count=incomplete=duration=starts=0
    ids=[]
    exposed=sum(b-a for a,b in exposure)
    for row_id,event,started in rows:
        begin,end=event.observed_start_ns,event.observed_end_ns
        # Zero-duration observations count only in the window containing
        # their start; events ending at its left boundary do not overlap.
        if begin>=window.end_ns or (end<=window.start_ns and begin<window.start_ns):
            continue
        count+=1
        duration+=max(0,min(end,window.end_ns)-max(begin,window.start_ns))
        complete=started and event.transition==ENDED
        if not complete:incomplete+=1
        if complete and any(a<=begin<b for a,b in exposure):
            starts+=1
            if len(ids)<MAX_EVIDENCE:ids.append(row_id)
    return WindowStats(count,incomplete,duration,exposed,starts,
                       starts*3600*NS/exposed if exposed else 0.,
                       tuple(ids),starts>len(ids))


def analyze(path,context,*,label,taxonomy,model,baseline,current,
            location_kind=ALL_LOCATIONS,zone_id="",exposure_provider="",
            min_events=3,ratio_threshold=2.,history_integrity=True):
    """One coherent DB snapshot and two bounded windows.

    Distinct events overlap a window, durations are clipped sums of observed
    event-seconds (not unique clock time). Rate numerator is complete starts
    during caller-reported exposure. Scope is exact context/taxonomy/model;
    a place filter is attribution at event start, not occupancy over duration.
    """
    if (not all(text_ok(v) for v in (label,taxonomy,model)) or
            not text_ok(zone_id,False) or not text_ok(exposure_provider,False) or
            type(min_events) is not int or not 1<=min_events<=1000 or
            not isinstance(ratio_threshold,(int,float)) or
            not math.isfinite(ratio_threshold) or not 1.1<=ratio_threshold<=10. or
            location_kind not in (ALL_LOCATIONS,OBSERVER,SOURCE) or
            bool(zone_id)!=(location_kind!=ALL_LOCATIONS) or
            not isinstance(baseline,Window) or not isinstance(current,Window) or
            baseline.end_ns>current.start_ns):
        raise ValueError("invalid analysis scope, windows or thresholds")
    be=baseline.merged_exposure();ce=current.merged_exposure()
    if bool(be or ce)!=bool(exposure_provider):
        raise ValueError("explicit exposure provider is required")
    with closing(sqlite3.connect(Path(path).resolve().as_uri()+"?mode=ro",uri=True,timeout=.10)) as db:
        # Cap query CPU time even when most rows are incompatible; no
        # unbounded full-history read in a ROS service callback.
        deadline=time.monotonic()+.20
        db.set_progress_handler(lambda: int(time.monotonic()>deadline),1000)
        rows=db.execute("""SELECT e.id,e.payload,e.started FROM events e
            WHERE e.context=? AND e.label=?
            AND json_extract(e.payload,'$.taxonomy')=? AND json_extract(e.payload,'$.model_id')=?
            AND ((json_extract(e.payload,'$.observed_start_ns')<?
              AND (json_extract(e.payload,'$.observed_end_ns')>? OR json_extract(e.payload,'$.observed_start_ns')>=?))
              OR (json_extract(e.payload,'$.observed_start_ns')<?
              AND (json_extract(e.payload,'$.observed_end_ns')>? OR json_extract(e.payload,'$.observed_start_ns')>=?)))
            AND (?=255 OR EXISTS (SELECT 1 FROM spatial p WHERE p.event_row=e.id AND p.kind=? AND p.zone=?))
            ORDER BY e.id LIMIT ?""",(context.key(),label,taxonomy,model,
            baseline.end_ns,baseline.start_ns,baseline.start_ns,
            current.end_ns,current.start_ns,current.start_ns,
            location_kind,location_kind,zone_id,MAX_CANDIDATES+1)).fetchall()
    if len(rows)>MAX_CANDIDATES:raise ValueError("query exceeds bounded candidate count; narrow windows")
    records=[(r[0],Event(**json.loads(r[1])),bool(r[2])) for r in rows]
    b,c=_stats(records,baseline,be),_stats(records,current,ce)
    ratio=0.
    if not b.exposure_ns or not c.exposure_ns:advisory="unknown_exposure"
    elif not history_integrity or b.incomplete_events or c.incomplete_events:advisory="history_incomplete"
    elif b.completed_starts<min_events or c.completed_starts<min_events:advisory="insufficient_events"
    else:
        ratio=c.observed_rate_per_hour/b.observed_rate_per_hour
        if ratio>=ratio_threshold:advisory="increase"
        elif ratio<=1./ratio_threshold:advisory="decrease"
        else:advisory="no_threshold_crossing"
    return PatternResult(b,c,advisory,ratio,exposure_provider)

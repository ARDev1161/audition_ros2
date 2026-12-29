import sys
from pathlib import Path
import tempfile
import json
import unittest
from dataclasses import replace, asdict
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory_store import Store,Context,Event,STARTED,UPDATED,ENDED,CANCELLED
from spatial import Location,OBSERVER,SOURCE
from patterns import Window, analyze

NS=1_000_000_000
CTX=Context("robot","/audition","replay","simulation","epoch","office","r1")


class Patterns(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.path=Path(self.temp.name)/"history.sqlite"
        self.s=Store(self.path,CTX)
        self.seq=0
    def tearDown(self):
        self.s.close();self.temp.cleanup()
    def add(self,ident,start,end,*,model="m",taxonomy="t",label="machine",zone="",terminal=ENDED,started=True):
        self.seq+=1
        e=Event("session", self.seq, ident,"source",1,label,taxonomy,model,"mic",
                start*NS,start*NS,start*NS,STARTED,0,.8,"")
        loc=Location(OBSERVER,start*NS,"map","tf2","exact-time",(1.,1.,0.),
                     orientation=(0.,0.,0.,1.),zone=zone,zone_status="known" if zone else "unconfigured") if zone else None
        if started:
            self.assertEqual(self.s.admit(e,loc),"accepted")
            self.seq+=1
        self.assertEqual(self.s.admit(replace(e,sequence=self.seq,transition=terminal,
             observed_end_ns=end*NS,stamp_ns=end*NS),loc),"accepted")
        return self.s.query()[-1].row_id
    def query(self,base=None,current=None,**kw):
        return analyze(self.path,CTX,label="machine",taxonomy="t",model="m",
             baseline=base or Window(0,10*NS,((0,10*NS),)),
             current=current or Window(10*NS,20*NS,((10*NS,20*NS),)),
             exposure_provider="fixture",min_events=2,ratio_threshold=2.,**kw)
    def test_dedup_duration_boundary_and_exposure_union(self):
        self.add("cross",8,12)
        self.add("outside",20,22)
        self.add("base",1,4)
        result=self.query(Window(0,10*NS,((0,6*NS),(4*NS,10*NS))),
                          Window(10*NS,20*NS,((10*NS,20*NS),)))
        self.assertEqual((result.baseline.distinct_events,result.current.distinct_events),(2,1))
        self.assertEqual((result.baseline.observed_duration_ns,result.current.observed_duration_ns),(5*NS,2*NS))
        self.assertEqual(result.baseline.exposure_ns,10*NS)
        self.assertEqual((result.baseline.completed_starts,result.current.completed_starts),(2,0))
        self.assertEqual(result.advisory,"insufficient_events")
    def test_rate_change_is_exact_scope_and_normalized(self):
        ids=[self.add(str(i),i, i+1) for i in (1,3)]
        ids.extend(self.add(str(i),i,i+1) for i in (11,13,15,17))
        self.add("different_model",12,13,model="other")
        self.add("different_taxonomy",14,15,taxonomy="other")
        self.add("different_label",16,17,label="speech")
        result=self.query()
        self.assertEqual((result.baseline.completed_starts,result.current.completed_starts),(2,4))
        self.assertEqual(result.advisory,"increase")
        self.assertEqual(result.rate_ratio,2.)
        self.assertEqual(set(result.baseline.evidence_ids+result.current.evidence_ids),set(ids))
        # Twice the exposure, twice the count: same measured rate.
        result=self.query(Window(0,10*NS,((0,5*NS),)))
        self.assertEqual(result.advisory,"no_threshold_crossing")
        self.assertEqual(result.rate_ratio,1.)
    def test_no_exposure_or_incomplete_history_cannot_infer_change(self):
        for i in (1,3,11,13,15,17):self.add(str(i),i,i+1)
        self.assertEqual(self.query(Window(0,10*NS)).advisory,"unknown_exposure")
        self.assertEqual(self.query(history_integrity=False).advisory,"history_incomplete")
        self.add("lost_start",12,13,started=False)
        result=self.query()
        self.assertEqual(result.advisory,"history_incomplete")
        self.assertEqual(result.current.incomplete_events,1)
    def test_zone_scope_and_map_context(self):
        self.add("base",1,2,zone="kitchen")
        self.add("cur",11,12,zone="office")
        self.add("cur2",13,14,zone="kitchen")
        r=self.query(location_kind=OBSERVER,zone_id="kitchen")
        self.assertEqual((r.baseline.distinct_events,r.current.distinct_events),(1,1))
        self.assertEqual(self.query(location_kind=SOURCE,zone_id="kitchen").current.distinct_events,0)
        other=replace(CTX,map_revision="r2")
        r=analyze(self.path,other,label="machine",taxonomy="t",model="m",
                  baseline=Window(0,10*NS),current=Window(10*NS,20*NS))
        self.assertEqual((r.baseline.distinct_events,r.current.distinct_events),(0,0))
    def test_decrease_and_missing_current_are_distinct(self):
        for i in (1,3,5,7,11,13):self.add(str(i),i,i+1)
        result=self.query()
        self.assertEqual(result.advisory,"decrease")
        self.assertEqual(result.rate_ratio,.5)
        result=self.query(current=Window(21*NS,30*NS,((21*NS,30*NS),)))
        self.assertEqual(result.advisory,"insufficient_events")
        self.assertEqual(result.current.completed_starts,0)
    def test_bounded_evidence_preserves_exact_count(self):
        for i in range(101):self.add(str(i),1,2)
        result=self.query()
        self.assertEqual(result.baseline.completed_starts,101)
        self.assertEqual(len(result.baseline.evidence_ids),100)
        self.assertTrue(result.baseline.evidence_truncated)
    def test_query_limit_refuses_truncated_statistics(self):
        # Bulk-create the same durable row format to exercise the actual
        # read-only query bound without thousands of fsyncs.
        self.s.db.execute("INSERT INTO streams VALUES(?,?,?)",(CTX.key(),"bulk","00000000000000000001"))
        event=Event("bulk",1,"id","source",1,"machine","t","m","mic",
                    NS,NS,2*NS,ENDED,0,.8,"")
        rows=[(CTX.key(),"bulk",str(i),"machine",json.dumps(asdict(replace(event,event_id=str(i)))),
               1,ENDED,1,1) for i in range(4097)]
        self.s.db.execute("BEGIN")
        self.s.db.executemany("INSERT INTO events(context,session,event_id,label,payload,started,transition,first_ingest,last_ingest) VALUES(?,?,?,?,?,?,?,?,?)",rows)
        self.s.db.execute("COMMIT")
        with self.assertRaisesRegex(ValueError,"bounded candidate count"):
            self.query()
    def test_invalid_windows_and_exposure_rejected(self):
        for invalid in (Window(10*NS,20*NS),Window(0,10*NS,((-1,1),)),
                        Window(0,10*NS,((3,2),))):
            with self.assertRaises(ValueError):self.query(invalid)
        with self.assertRaises(ValueError):self.query(location_kind=SOURCE,zone_id="")
        with self.assertRaises(ValueError):self.query(location_kind=5,zone_id="a")


if __name__=="__main__":unittest.main()

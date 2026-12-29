import sys
import tempfile
import unittest
from pathlib import Path
from dataclasses import replace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory_store import Store,Context,Event,Enrichment,STARTED,ENDED,CANCELLED
from spatial import Places,observer_location,source_location,Location,OBSERVER,BEARING,SOURCE
from revisit import RevisitAdvisor

NS=1_000_000_000
CTX=Context("robot","/audition","replay","simulation","e1","office","r1")
PLACES=Places("map",{"kitchen":((0,0),(4,0),(4,4),(0,4)),
                     "office":((5,0),(10,0),(10,4),(5,4))})
COV=(.01,0.,0.,0.,.01,0.,0.,0.,.01)


class Revisit(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.path=Path(self.tmp.name)/"memory.sqlite"
        self.store=Store(self.path,CTX)
        self.advisor=RevisitAdvisor(self.path,CTX,"map","metric")
        self.seq=0
    def tearDown(self):
        self.store.close();self.tmp.cleanup()
    def add(self,ident,sec,*,xy=(1.,1.),source_xy=None,provider="metric",label="machine",
            taxonomy="t",model="m",started=True,terminal=ENDED,frame="map",places=PLACES):
        self.seq+=1
        begin=sec*NS
        e=Event("session",self.seq,ident,"source",1,label,taxonomy,model,"mic",
                begin,begin,begin,STARTED,0,.8,"")
        obs=None if xy is None else observer_location(begin,frame,(*xy,0.),(0.,0.,0.,1.),places)
        if started:
            self.assertEqual(self.store.admit(e,obs),"accepted")
            self.seq+=1
        self.assertEqual(self.store.admit(replace(e,sequence=self.seq,transition=terminal,
                stamp_ns=begin+NS,observed_end_ns=begin+NS),obs),"accepted")
        if source_xy is not None:
            loc=source_location(begin,"map",provider,"independent",(*source_xy,0.),COV,PLACES)
            self.assertEqual(self.store.attach(Enrichment(CTX.key(),e.session,e.event_id,
                e.source_id,e.source_generation,loc)),"spatial_accepted")
        return self.store.query()[-1].row_id
    def query(self,ids,**overrides):
        opts=dict(context=CTX,evidence_ids=ids,label="machine",taxonomy="t",model="m",
                  location_kind=OBSERVER,now_ns=20*NS,steady_ns=100*NS,
                  lookback_ns=20*NS,ttl_ms=1000,max_proposals=10)
        opts.update(overrides)
        return self.advisor.propose(**opts)
    def accept(self,p,**overrides):
        opts=dict(context=CTX,proposal_id=p.proposal_id,now_ns=20*NS+1,steady_ns=100*NS+1)
        opts.update(overrides)
        return self.advisor.accept(**opts)
    def test_rank_dedup_use_real_latest_pose_and_separate_source(self):
        a=self.add("a",8,xy=(1.,1.),source_xy=(8.,1.))
        b=self.add("b",10,xy=(2.,1.),source_xy=(7.,1.))
        c=self.add("c",12,xy=(6.,1.))
        p=self.query([a,b,a,c])
        self.assertEqual([q.location.zone for q in p],["kitchen","office"])
        self.assertEqual(p[0].evidence_ids,(a,b))
        self.assertEqual(p[0].location.vector,(2.,1.,0.))
        self.assertEqual(p[0].location.kind,OBSERVER)
        self.assertEqual(p[0].latest_observed_start_ns,10*NS)
        src=self.query([a,b,c],location_kind=SOURCE)
        self.assertEqual(len(src),1)
        self.assertEqual(src[0].location.kind,SOURCE)
        self.assertEqual(src[0].location.vector,(7.,1.,0.))
        self.assertEqual(src[0].evidence_ids,(a,b))
    def test_reject_unknown_ambiguous_old_future_incomplete_and_wrong_provider(self):
        absent=self.add("absent",10,xy=None)
        boundary=self.add("boundary",11,xy=(4.,1.),source_xy=(5.05,1.))
        incomplete=self.add("incomplete",12,started=False)
        canceled=self.add("canceled",12,terminal=CANCELLED)
        older=self.add("older",1,source_xy=(8.,1.))
        future=self.add("future",23)
        wrong_frame=self.add("wrong_frame",10,frame="odom")
        wrong_provider=self.add("wrong_provider",12,xy=None,source_xy=(8.,1.),provider="untrusted")
        ids=[absent,boundary,incomplete,canceled,older,future,wrong_frame,wrong_provider]
        self.assertEqual(self.query(ids,lookback_ns=10*NS),())
        self.assertEqual(self.query(ids,lookback_ns=10*NS,location_kind=SOURCE),())
        with self.assertRaises(ValueError):self.query(ids,location_kind=BEARING)
    def test_strict_context_model_ids_and_bounds(self):
        a=self.add("a",10)
        b=self.add("b",12,model="different")
        with self.assertRaises(ValueError):self.query([a,b])
        with self.assertRaises(ValueError):self.query([a,999])
        with self.assertRaises(ValueError):self.query([a],context=replace(CTX,map_revision="r2"))
        with self.assertRaises(ValueError):self.query([a]*101)
        with self.assertRaises(ValueError):self.query([a],ttl_ms=60001)
        with self.assertRaises(ValueError):self.query([a],max_proposals=17)
        with self.assertRaises(ValueError):self.query([a],now_ns=0)
    def test_accept_is_one_shot_revalidates_context_and_retained_evidence(self):
        a=self.add("a",10)
        p=self.query([a])[0]
        with self.assertRaises(ValueError):self.accept(p,context=replace(CTX,epoch="other"))
        self.assertEqual(self.accept(p),p)
        with self.assertRaises(ValueError):self.accept(p)
        p=self.query([a],now_ns=20*NS+2,steady_ns=100*NS+2)[0]
        self.store.db.execute("DELETE FROM events WHERE id=?",(a,))
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=20*NS+3,steady_ns=100*NS+3)
    def test_expiry_on_either_clock_and_rollback_fence(self):
        a=self.add("a",10)
        p=self.query([a])[0]
        self.assertEqual(p.expires_context_ns,21*NS)
        with self.assertRaises(ValueError):self.accept(p,now_ns=20*NS+1,steady_ns=101*NS)
        p=self.query([a],now_ns=20*NS+2,steady_ns=101*NS+1)[0]
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=p.expires_context_ns,steady_ns=101*NS+2)
        p=self.query([a],now_ns=22*NS,steady_ns=102*NS)[0]
        with self.assertRaises(ValueError):self.accept(p,now_ns=21*NS,steady_ns=103*NS)
        with self.assertRaises(ValueError):self.query([a],now_ns=24*NS,steady_ns=104*NS)
    def test_exact_unconfigured_coordinate_not_assumed_zone_and_cache_bound(self):
        unconfigured=Places("map",{})
        a=self.add("a",10,places=unconfigured,xy=(1.,2.))
        b=self.add("b",12,places=unconfigured,xy=(1.,2.))
        p=self.query([a,b])[0]
        self.assertEqual(p.location.zone,"")
        self.assertEqual(p.location.vector,(1.,2.,0.))
        self.assertEqual(p.evidence_ids,(a,b))
        for i in range(1,66):
            self.query([a],now_ns=20*NS+i,steady_ns=100*NS+i)
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=20*NS+67,steady_ns=100*NS+67)
        self.assertLessEqual(self.advisor.pending_count,64)


    def test_reset_to_zero_fences_even_if_clock_later_recovers(self):
        a=self.add("a",10)
        p=self.query([a])[0]
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=0,steady_ns=100*NS+1)
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=20*NS+2,steady_ns=100*NS+2)

    def test_expiry_checked_again_after_database_validation(self):
        a=self.add("a",10)
        p=self.query([a])[0]
        with self.assertRaises(ValueError):
            self.accept(p,recheck_clock=lambda:(21*NS,101*NS))

    def test_recheck_lookback_boundary(self):
        a=self.add("a",10)
        p=self.query([a],lookback_ns=10*NS)[0]
        with self.assertRaises(ValueError):
            self.accept(p,now_ns=20*NS,steady_ns=100*NS,
                        recheck_clock=lambda:(20*NS+1,100*NS+1))


if __name__=="__main__":unittest.main()

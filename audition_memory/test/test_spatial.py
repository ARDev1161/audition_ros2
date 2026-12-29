import sys
from pathlib import Path
import tempfile
import sqlite3
import json
import unittest
from dataclasses import replace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory_store import Store,Context,Event,Enrichment,place_summary,STARTED,ENDED
from spatial import Places,Location,BEARING,observer_location,source_location,covariance_valid

CTX=Context("robot","/audition","replay","simulation","e1","office","r1")
COV=(.01,0.,0.,0.,.01,0.,0.,0.,.01)
E=Event("session",1,"event","source",3,"Speech","a","m","mic",12,10,10,STARTED,0,.9,"")


class Spatial(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.path=Path(self.temp.name)/"memory.sqlite"
        cfg=Path(self.temp.name)/"zones.json"
        cfg.write_text(json.dumps(dict(map_id="office",map_revision="r1",frame="map",
            zones=[dict(id="kitchen",polygon=[[0,0],[4,0],[4,4],[0,4]]),
                   dict(id="office",polygon=[[5,0],[10,0],[10,4],[5,4]])])))
        self.places=Places.load(cfg,CTX,"map")
        self.s=Store(self.path,CTX,spatial_signature="test",max_rows=3)
    def tearDown(self):
        self.s.close();self.temp.cleanup()
    def obs(self,xy=(1,1),stamp=10):
        return observer_location(stamp,"map",(*xy,0),(0.,0.,0.,1.),self.places)
    def source(self,xy=(8,1),stamp=10,cov=COV):
        return source_location(stamp,"map","verified-fixture","metric-fixture",(*xy,0),cov,self.places)
    def evidence(self,loc,**kwargs):
        return replace(Enrichment(CTX.key(),E.session,E.event_id,E.source_id,E.source_generation,loc),**kwargs)
    def test_spatial_query_reopen_and_exact_provenance(self):
        self.assertEqual(self.s.admit(E),"accepted")
        self.assertIsNone(self.s.query()[0].observer)
        self.assertEqual(self.s.admit(replace(E,sequence=2,transition=ENDED),self.obs()),"accepted")
        self.assertEqual(self.s.attach(self.evidence(self.source(),source_generation=4)),"spatial_rejected")
        self.assertEqual(self.s.attach(self.evidence(self.source(stamp=11))),"spatial_rejected")
        self.assertEqual(self.s.attach(self.evidence(self.source(),context_key=replace(CTX,map_revision="r2").key())),"spatial_rejected")
        bearing=Location(BEARING,10,"mic","bearing-fixture","doa",(1.,0.,0.),origin=(0.,0.,0.))
        self.assertEqual(self.s.attach(self.evidence(bearing)),"spatial_accepted")
        self.assertIsNone(self.s.query()[0].source)
        self.assertEqual(self.s.attach(self.evidence(self.source())),"spatial_accepted")
        self.assertEqual(self.s.attach(self.evidence(self.source((2,1)))),"spatial_duplicate")
        self.assertEqual(self.s.query(heard_in_zone="office"),[])
        self.assertEqual(self.s.query(source_in_zone="kitchen"),[])
        row=self.s.query(heard_in_zone="kitchen",source_in_zone="office")[0]
        self.assertEqual(row.observer,self.obs());self.assertEqual(row.source,self.source())
        self.assertEqual(row.bearing,bearing)
        self.assertEqual(place_summary(self.path,CTX),(1,{"kitchen":[1,0],"office":[0,1]},0,0))
        self.s.close();self.s=Store(self.path,CTX,spatial_signature="test")
        self.assertEqual(self.s.query()[0],row)
        with self.assertRaises(ValueError):Store(self.path,CTX,spatial_signature="different")
        with self.assertRaises(ValueError):Places.load(Path(self.temp.name)/"zones.json",replace(CTX,map_revision="r2"),"map")
    def test_invalid_uncertain_spatial_and_cascade(self):
        self.assertIsNone(self.source(cov=(1,2,0,2,1,0,0,0,1))) # not PSD
        self.assertEqual(self.source((5.05,1)).zone_status,"ambiguous")
        self.assertEqual(self.obs((4,1)).zone_status,"ambiguous")
        self.assertEqual(self.obs((-1,1)).zone_status,"outside")
        self.assertEqual(self.s.admit(E,self.obs(stamp=11)),"rejected")
        self.assertEqual(self.s.admit(replace(E,transition=ENDED),self.obs()),"accepted")
        self.assertEqual(self.s.attach(self.evidence(self.source())),"spatial_accepted")
        self.s.db.execute("UPDATE events SET last_ingest=0")
        self.s.housekeeping()
        self.assertEqual(self.s.db.execute("SELECT count(*) FROM spatial").fetchone()[0],0)
        self.assertEqual(self.s.attach(self.evidence(self.source())),"spatial_rejected")
    def test_v1_migration_preserves_history(self):
        self.assertEqual(self.s.admit(E),"accepted")
        # Simulate a durable v1 database: snapshot exact legacy tables/version.
        self.s.db.execute("DROP TABLE spatial")
        self.s.db.execute("DROP TABLE spatial_context")
        self.s.db.execute("PRAGMA user_version=1")
        self.s.close()
        self.s=Store(self.path,CTX,spatial_signature="test")
        self.assertEqual(self.s.db.execute("PRAGMA user_version").fetchone()[0],2)
        self.assertEqual(self.s.query()[0].event,E)
        self.assertIsNone(self.s.query()[0].observer)
        self.assertEqual(self.s.admit(replace(E,sequence=2,transition=ENDED),self.obs()),"accepted")
        self.assertEqual(self.s.query()[0].observer,self.obs())


if __name__=="__main__":unittest.main()

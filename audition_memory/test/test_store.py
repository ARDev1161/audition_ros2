import sys
from pathlib import Path
import tempfile
import sqlite3
import time
import unittest
from dataclasses import replace
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from memory_store import Context, Event, Store, Writer, STARTED, UPDATED, ENDED, CANCELLED

CTX = Context("robot-a","/audition","live","ros","epoch-1","office","r1")
def event(sequence=1, transition=STARTED, session="a", event_id="e", **kw):
    e = Event(session,sequence,event_id,"s",1,"speech","taxonomy-v1","model-v1",
              "microphones",10,1,9,transition,0,.9,
              "ended" if transition >= ENDED else "")
    return replace(e,**kw)

class StoreTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name)/"memory.sqlite"
        self.store = Store(self.path, CTX, max_rows=4, max_sessions=4,
                           max_age_s=100000, quota_bytes=2*1024*1024)
    def tearDown(self):
        self.store.close()
        self.tmp.cleanup()
    def test_reopen_dedup_terminal_and_order(self):
        self.assertEqual(self.store.admit(event()),"accepted")
        self.assertEqual(self.store.admit(event()),"duplicate")
        self.assertEqual(self.store.admit(event(3,ENDED)),"accepted")
        self.assertEqual(self.store.admit(event(2,UPDATED)),"duplicate")
        self.assertEqual(self.store.admit(event(4,STARTED)),"rejected")
        self.store.close()
        self.store=Store(self.path,CTX)
        rows=self.store.query()
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0].event.transition,ENDED)
        self.assertTrue(rows[0].started_seen)
        self.assertEqual(self.store.admit(event(3,ENDED)),"duplicate")
    def test_incomplete_and_session_context_partition(self):
        self.assertEqual(self.store.admit(event(6,CANCELLED)),"accepted")
        self.assertFalse(self.store.query()[0].started_seen)
        self.assertEqual(self.store.admit(event(1,STARTED,"b")),"accepted")
        self.assertEqual(len(self.store.query()),2)
        other=Store(self.path,replace(CTX,epoch="epoch-2"))
        try:
            self.assertEqual(other.query(),[])
            self.assertEqual(other.admit(event()),"accepted")
            self.assertEqual(len(other.query()),1)
        finally: other.close()
        self.assertEqual(len(self.store.query()),2)
    def test_malformed_or_changed_identity_cannot_mutate_existing_event(self):
        self.assertEqual(self.store.admit(event()),"accepted")
        for bad in (event(2,UPDATED,score=float("nan")),
                    event(2,UPDATED,score_kind=1,score=1.2),
                    event(2,UPDATED,observed_end_ns=0),
                    event(2,UPDATED,source_id="wrong"),
                    event(2,UPDATED,class_label="changed")):
            self.assertEqual(self.store.admit(bad),"rejected")
        self.assertEqual(self.store.admit(event(2,UPDATED)),"accepted")
        self.assertEqual(self.store.query()[0].event.sequence,2)
    def test_quota_row_bound_and_keyset_page(self):
        for i in range(1,5):
            self.assertEqual(self.store.admit(event(i,ENDED,event_id=str(i))),"accepted")
        self.assertEqual(self.store.admit(event(5,STARTED,event_id="5")),"accepted")
        p1=self.store.query(limit=2)
        p2=self.store.query(after_id=p1[-1].row_id,limit=2)
        self.assertEqual(len({r.row_id for r in p1+p2}),4)
        self.assertEqual(self.store.admit(event(1,ENDED,event_id="1")),"duplicate")
        self.assertEqual(self.store.pruned,1)
        self.assertLess(self.store.physical_bytes(),2*1024*1024)
    def test_full_of_open_records_is_not_silently_closed(self):
        for i in range(1,5):
            self.assertEqual(self.store.admit(event(i,event_id=str(i))),"accepted")
        self.assertEqual(self.store.admit(event(5,event_id="5")),"capacity")
        self.assertEqual(len(self.store.query()),4)
        self.assertTrue(all(r.event.transition == STARTED for r in self.store.query()))
        self.assertEqual(self.store.admit(event(6,ENDED,event_id="1")),"accepted")
    def test_retention_preserves_stream_cursor(self):
        self.assertEqual(self.store.admit(event(1,ENDED)),"accepted")
        self.store.db.execute("UPDATE events SET last_ingest=0")
        self.store.housekeeping()
        self.assertEqual(self.store.query(),[])
        self.assertEqual(self.store.admit(event(1,ENDED)),"duplicate")
        self.assertEqual(self.store.pruned,1)
        self.assertEqual(self.store.admit(event((1<<64)-1,ENDED,event_id="large")),"accepted")
        self.assertEqual(self.store.query()[0].event.sequence,(1<<64)-1)

    def test_writer_backpressure_and_write_failure_are_observable(self):
        self.store.close()
        writer=Writer(self.path,CTX,queue_depth=1)
        try:
            # Hold a real SQLite write lock, making the single writer
            # unavailable. No mock of a blocked backend.
            with sqlite3.connect(self.path,isolation_level=None) as locker:
                locker.execute("BEGIN IMMEDIATE")
                start=time.monotonic()
                for i in range(1,11):
                    writer.submit(event(i,event_id=str(i)))
                self.assertLess(time.monotonic()-start,.25)
                self.assertGreater(writer.status()["dropped"],0)
                deadline=time.monotonic()+2
                while writer.status()["write_errors"]==0 and time.monotonic()<deadline:
                    time.sleep(.025)
                self.assertGreater(writer.status()["write_errors"],0)
                locker.execute("ROLLBACK")
        finally: writer.close()
        self.assertEqual(sum(writer.status()[k] for k in
             ("accepted","rejected","duplicate","capacity","dropped","write_errors")),10)

    def test_async_writer_persists_after_stop_and_reopen(self):
        self.store.close()
        writer=Writer(self.path,CTX,queue_depth=2)
        self.assertTrue(writer.submit(event()))
        writer.close()
        self.assertEqual(writer.status()["accepted"],1)
        self.store=Store(self.path,CTX)
        self.assertEqual(self.store.query()[0].event.event_id,"e")

if __name__ == "__main__": unittest.main()

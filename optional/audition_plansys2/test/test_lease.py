import os
from pathlib import Path
import sys
import tempfile
import sqlite3
import unittest
from dataclasses import replace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lease import Context,Evidence,Config,Journal,Bridge,Outcome

NOW=10_000_000_000
STEADY=20_000_000_000
CONTEXT=Context("bot","audition","live","ros","epoch_1","map","rev1")
FACT=("alarm","kitchen")
CONFIG=Config(CONTEXT,"map","acoustic_demo","/planner",
              {("alarm","tax1","model1"):"alarm"},{"room_1":"kitchen"},1000)
PROPOSAL=Evidence("0123456789abcdef0123456789abcdef",CONTEXT,"alarm","tax1","model1",
                  0,True,"tf2","exact_observed_start","map","room_1","known",
                  8_000_000_000,9_000_000_000,9_900_000_000,11_000_000_000,1100,(1,2))


class Gateway:
    def __init__(self):
        self.accept_calls=0;self.add_calls=0;self.remove_calls=0;self.facts=set()
        self.proposal=PROPOSAL;self.signature=True;self.instances=True
        self.add_outcome=Outcome.SUCCESS;self.remove_outcome=Outcome.SUCCESS
        self.late={};self.last_id=None
    def validate_domain(self,config):
        if not self.signature:raise ValueError("predicate schema mismatch")
    def validate_instances(self,fact):
        if not self.instances:raise ValueError("instance type mismatch")
    def accept(self,context,proposal_id):
        self.accept_calls+=1
        return self.proposal
    def exists(self,fact):return fact in self.facts
    def add(self,fact,operation_id):
        self.add_calls+=1;self.last_id=operation_id
        if self.add_outcome==Outcome.SUCCESS:self.facts.add(fact)
        return self.add_outcome
    def remove(self,fact,operation_id):
        self.remove_calls+=1;self.last_id=operation_id
        if self.remove_outcome==Outcome.SUCCESS:self.facts.discard(fact)
        return self.remove_outcome
    def poll(self,operation_id):return self.late.pop(operation_id,Outcome.UNKNOWN)
    def forget(self,operation_id):self.late.pop(operation_id,None)


class LeaseTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.path=Path(self.tmp.name)/"journal.sqlite"
        self.gateway=Gateway();self.now=NOW;self.steady=STEADY
        self.open()
    def open(self,enabled=True,config=CONFIG):
        self.journal=Journal(self.path,config.binding)
        self.addCleanup(self.journal.close)
        self.bridge=Bridge(config,self.journal,self.gateway,lambda:(self.now,self.steady),enabled=enabled)
    def apply(self,context=CONTEXT,confirm=True):
        return self.bridge.apply(context,PROPOSAL.proposal_id,confirm)
    def test_default_read_only_and_refusal_do_not_consume_proposal(self):
        self.journal.close();self.open(False)
        for confirmed in (False,True):
            self.assertFalse(self.apply(confirm=confirmed).success)
        self.assertEqual(self.gateway.accept_calls,0);self.assertEqual(self.gateway.add_calls,0)
    def test_context_schema_and_typed_mapping_rejected(self):
        self.assertFalse(self.apply(replace(CONTEXT,map_revision="old")).success)
        self.gateway.signature=False
        self.assertFalse(self.apply().success);self.assertEqual(self.gateway.accept_calls,0)
        self.gateway.signature=True;self.gateway.instances=False
        self.assertFalse(self.apply().success);self.assertEqual(self.gateway.add_calls,0)
    def test_rejects_source_unknown_scope_expired_or_bad_provenance(self):
        for changes in ({"kind":2},{"kind":1},{"zone_status":"ambiguous"},{"zone":"other"},
                        {"context":replace(CONTEXT,clock_epoch="old")},{"frame":"odom"},
                        {"provider":"other"},{"method":"latest"},{"available":False},
                        {"taxonomy":"wrong"},{"expires_context_ns":NOW},{"evidence_ids":()},
                        {"proposal_id":"x"}):
            with self.subTest(changes=changes):
                self.gateway.proposal=replace(PROPOSAL,**changes)
                self.assertFalse(self.apply().success)
        self.assertEqual(self.gateway.add_calls,0)
    def test_add_expiry_and_preserve_unrelated_facts(self):
        other=("speech","lobby");self.gateway.facts.add(other)
        self.assertTrue(self.apply().success);self.assertIn(FACT,self.gateway.facts)
        self.assertEqual(self.gateway.add_calls,1)
        self.assertFalse(self.apply().success);self.assertEqual(self.gateway.add_calls,1)
        self.steady+=1_000_000_001
        self.bridge.tick()
        self.assertEqual(self.gateway.facts,{other});self.assertEqual(self.journal.rows(),[])
    def test_preexisting_identical_fact_never_owned_or_removed(self):
        self.gateway.facts.add(FACT)
        self.assertFalse(self.apply().success);self.assertEqual(self.journal.rows(),[])
        self.steady+=2_000_000_000;self.bridge.tick()
        self.assertIn(FACT,self.gateway.facts);self.assertEqual(self.gateway.remove_calls,0)
    def test_restart_retracts_owned_but_never_reasserts(self):
        self.assertTrue(self.apply().success);self.journal.close()
        self.open();self.bridge.tick()
        self.assertNotIn(FACT,self.gateway.facts);self.assertEqual(self.gateway.remove_calls,1)
        self.assertEqual(self.gateway.add_calls,1)
    def test_clock_rollback_revokes_and_disables_new_writes(self):
        self.assertTrue(self.apply().success)
        self.now=0;self.bridge.tick()
        self.assertNotIn(FACT,self.gateway.facts)
        self.now=NOW;self.assertFalse(self.apply().success)
    def test_timeout_add_absent_keeps_tombstone_and_removes_late_fact(self):
        self.gateway.add_outcome=Outcome.UNKNOWN
        self.assertFalse(self.apply().success);self.bridge.tick()
        self.assertEqual(len(self.journal.rows()),1)
        self.assertFalse(self.apply().success);self.assertEqual(self.gateway.add_calls,1)
        self.gateway.facts.add(FACT) # delayed server applied only original request
        self.bridge.tick()
        self.assertNotIn(FACT,self.gateway.facts)
        self.assertEqual(self.journal.rows(),[])
    def test_timeout_remove_blocks_readd_until_late_ack(self):
        self.assertTrue(self.apply().success)
        self.gateway.remove_outcome=Outcome.UNKNOWN
        self.steady+=1_000_000_001;self.bridge.tick();op=self.gateway.last_id
        self.gateway.facts.discard(FACT)
        self.bridge.tick()
        self.assertEqual(len(self.journal.rows()),1)
        self.assertFalse(self.apply().success);self.assertEqual(self.gateway.add_calls,1)
        self.gateway.late[op]=Outcome.SUCCESS;self.bridge.tick()
        self.assertEqual(self.journal.rows(),[])
    def test_expiry_during_acknowledged_add_forces_revoke(self):
        original=self.gateway.add
        def delayed(fact,op):
            outcome=original(fact,op)
            self.now+=2_000_000_000
            return outcome
        self.gateway.add=delayed
        self.assertFalse(self.apply().success)
        self.assertNotIn(FACT,self.gateway.facts)
        self.assertEqual(self.journal.rows(),[])

    def test_uncertain_removal_after_restart_never_reissues_or_discards_absent(self):
        self.assertTrue(self.apply().success)
        self.gateway.remove_outcome=Outcome.UNKNOWN
        self.steady+=1_000_000_001;self.bridge.tick()
        self.gateway.facts.discard(FACT)
        self.journal.close();self.open()
        self.bridge.tick()
        self.assertEqual(len(self.journal.rows()),1)
        self.assertFalse(self.apply().success)
        self.assertEqual(self.gateway.remove_calls,1)
        self.assertEqual(self.gateway.add_calls,1)

    def test_remove_ack_is_durable_even_if_postcondition_read_times_out(self):
        self.assertTrue(self.apply().success)
        exists=self.gateway.exists
        def flaky(fact):
            if self.gateway.remove_calls:
                self.gateway.exists=exists
                raise TimeoutError("post-remove read unavailable")
            return exists(fact)
        self.gateway.exists=flaky
        self.steady+=1_000_000_001;self.bridge.tick()
        self.assertEqual(len(self.journal.rows()),1)
        self.journal.close();self.open()
        self.bridge.tick()
        self.assertEqual(self.journal.rows(),[])
        self.assertEqual(self.gateway.remove_calls,1)

    def test_failed_post_add_verification_retires_fact(self):
        exists=self.gateway.exists
        def flaky(fact):
            if fact in self.gateway.facts and self.gateway.remove_calls==0:
                self.gateway.exists=exists
                raise TimeoutError("postcondition read unavailable")
            return exists(fact)
        self.gateway.exists=flaky
        self.assertFalse(self.apply().success)
        self.assertNotIn(FACT,self.gateway.facts)

    def test_refuses_unrelated_sqlite_without_modifying_schema(self):
        path=Path(self.tmp.name)/"history.sqlite"
        db=sqlite3.connect(path);db.execute("CREATE TABLE events(id INTEGER)")
        db.commit();db.close();path.chmod(0o600)
        original=path.read_bytes()
        with self.assertRaises(ValueError):Journal(path,CONFIG.binding)
        self.assertEqual(path.read_bytes(),original)

    def test_rejected_add_no_ownership_and_journal_file_private(self):
        self.gateway.add_outcome=Outcome.REJECTED
        self.assertFalse(self.apply().success);self.assertEqual(self.journal.rows(),[])
        self.assertEqual(self.path.stat().st_mode&0o777,0o600)
        with self.assertRaises((OSError,ValueError)):
            Journal(self.path,CONFIG.binding)
        self.journal.close()
        with self.assertRaises(ValueError):
            Journal(self.path,replace(CONFIG,domain="other").binding)

if __name__=="__main__":unittest.main()

"""Offline contract tests. No ROS environment needed."""
from dataclasses import replace
from itertools import product
from pathlib import Path
import json
import unittest

from demo import job_for, event_sequence, run
from policy import Table, observed, load_table, choose, decide, receipt_status


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.table = load_table("drum_60")
        self.job = replace(job_for(self.table),permit_b=True,permit_until_s=120.,ready_b_until_s=120.)
        self.full = (observed(self.job,"D",0,0.,120.),)
        self.empty = (observed(self.job,"D",1,0.,120.),)

    def test_all_public_models_against_exhaustive_completion(self):
        # The oracle independently enumerates completions instead of using extrema.
        models = json.loads(Path(__file__).with_name("models.json").read_text())["tables"]
        states = 0
        for name in models:
            table = load_table(name)
            for bits in product("01?",repeat=len(table.variables)):
                possible = [row for world,row in table.distances.items()
                            if all(b=="?" or b==v for b,v in zip(bits,world))]
                for approve,ready in product((False,True),repeat=2):
                    job = replace(job_for(table),permit_b=approve,permit_until_s=500.,
                                  ready_b_until_s=500. if ready else 0.)
                    obs = tuple(observed(job,k,int(b),0.,500.) for k,b in zip(table.variables,bits)
                                if b!="?")
                    outcome = decide(table,job,0.,obs)
                    a = all(row[0] is not None for row in possible)
                    blocked = all(row[0] is None for row in possible)
                    b = blocked and approve and ready and all(row[1] is not None for row in possible)
                    self.assertEqual(outcome.action=="SUGGEST_A",a,(name,bits))
                    self.assertEqual(outcome.action=="SUGGEST_B",b,(name,bits))
                    if not a and not blocked:
                        self.assertEqual(outcome.action,"NEED_EVIDENCE")
                    states += 1
        self.assertEqual(states,372)

    def test_no_late_fallback(self):
        result = decide(self.table,replace(self.job,due_s=30.),0.,self.empty)
        self.assertEqual(result.action,"HOLD_LATE_A")
        self.assertEqual(decide(self.table,self.job,0.,self.full).action,"SUGGEST_B")

    def test_missing_permission_or_confirmation(self):
        for param,reason in [
            (dict(permit_b=False),"HOLD_NO_PERMISSION"),
            (dict(permit_until_s=16.),"HOLD_NO_PERMISSION"),
            (dict(ready_b_until_s=0.),"HOLD_B_NOT_READY"),
            (dict(ready_b_until_s=15.),"HOLD_B_NOT_READY")]:
            self.assertEqual(decide(self.table,replace(self.job,**param),0.,self.full).action,reason)

    def test_time_boundaries(self):
        self.assertEqual(decide(self.table,self.job,self.job.due_s,self.empty).action,"HOLD_DEADLINE")
        t = decide(self.table,self.job,0.,self.full).estimated_finish_s
        self.assertEqual(decide(self.table,replace(self.job,due_s=t),0.,self.full).action,"SUGGEST_B")
        self.assertEqual(decide(self.table,self.job,0.,[replace(self.full[0],expires_s=t)]).action,
                         "NEED_EVIDENCE")

    def test_fresh_now_but_expires_before_use(self):
        stale = (replace(self.empty[0], expires_s=20.),)
        self.assertEqual(decide(self.table,self.job,0.,stale).action,"NEED_EVIDENCE")
        self.assertEqual(choose(self.table,self.job,0.,stale).first,"CHECK_D")
        self.assertEqual(choose(self.table,self.job,0.,stale,ttl_s=1.).first,"DEFER")
        self.assertEqual(choose(self.table,self.job,0.,stale,budget=0).first,"DEFER")

    def test_needs_evidence_and_no_automatic_b(self):
        self.assertEqual(decide(self.table,self.job,0.).action,"NEED_EVIDENCE")
        self.assertEqual(choose(self.table,self.job,0.,budget=0).first,"DEFER")

    def test_expiring_irrelevant_facts_do_not_cancel_valid_evidence(self):
        table = load_table("gates_60")
        task = job_for(table)
        obs = (observed(task,"X",1,0.,300.),observed(task,"Z",1,0.,1.))
        result = decide(table,task,0.,obs)
        self.assertEqual(result.action,"SUGGEST_A")
        self.assertEqual(result.evidence,"X=1")

    def test_model_binding_and_conflicting_facts(self):
        original = self.empty[0]
        for field,val in [("revision","old"),("session","old"),("case","gates_60"),
                          ("variable","X"),("absent",True),("observed_s",5.),
                          ("expires_s",float("nan"))]:
            with self.assertRaises(ValueError):
                decide(self.table,self.job,0.,[replace(original,**{field:val})])
        with self.assertRaises(ValueError):
            decide(self.table,self.job,0.,self.full+self.empty)
        with self.assertRaises(ValueError):
            decide(self.table,replace(self.job,revision="stale"),0.)

    def test_bad_orders_and_bad_table(self):
        for fields in (dict(permit_b="false"),dict(speed_mps=0.),dict(due_s=float("inf"))):
            with self.assertRaises(ValueError):
                replace(self.job,**fields)
        with self.assertRaises(ValueError):
            Table("wrong","r1","D",{"0":[1.,1.],"1":[None,1.]})
        with self.assertRaises(ValueError):
            Table("wrong","r1","D",{"0":[1.,1.]})

    def test_optimal_first_query_changes(self):
        result = run()["gates"]
        self.assertEqual(result["45"]["equal_cost"]["first"],"SUGGEST_A")
        self.assertEqual(result["60"]["equal_cost"]["expected_probe_s"],1.5)
        self.assertEqual(result["65"]["equal_cost"]["first"],"CHECK_Z")
        self.assertEqual(result["65"]["equal_cost"]["expected_probe_s"],1.75)
        self.assertEqual(result["65"]["far_cost_5"]["first"],"CHECK_X")
        self.assertEqual(result["65"]["far_cost_5"]["expected_probe_s"],5.25)
        self.assertEqual(result["65"]["one_query"]["first"],"DEFER")

    def test_policy_values_match_execution_in_all_eight_worlds(self):
        for suffix in ("45","60","65"):
            table=load_table("gates_"+suffix)
            job=job_for(table)
            for far,budget in product((1.,5.),(1,2,3)):
                costs=dict(X=1.,Y=1.,Z=far)
                prediction=choose(table,job,0.,costs=costs,budget=budget)
                total=accepted=0
                for bits in table.distances:
                    # The selected world is visible only to this evaluator.
                    world=dict(zip(table.variables,map(int,bits)))
                    obs=()
                    t=0.
                    for k in range(budget+1):
                        action=choose(table,job,t,obs,costs=costs,budget=budget-k).first
                        if not action.startswith("CHECK_"):
                            break
                        var=action[-1]
                        t+=costs[var]
                        obs+=(observed(job,var,world[var],t,t+600.),)
                    total+=t
                    accepted+=int(action=="SUGGEST_A")
                self.assertEqual(total/8,prediction.expected_probe_s)
                self.assertEqual(accepted/8,prediction.expected_suggest_rate)

    def test_receipt_requires_all_events_in_order(self):
        ok=event_sequence(self.job,"B")
        def check(events):
            return receipt_status(events,self.job,"M-017","B")
        self.assertEqual(check(ok),"SIGNED_ON_TIME")
        self.assertEqual(check(ok[:-1]),"INCOMPLETE")
        self.assertEqual(check(ok[:2]+ok[3:]),"REJECTED")
        self.assertEqual(check(ok+[ok[-1]]),"REJECTED")
        for key, value in (("order","other"),("session","old"),("time_s",1.),
                           ("destination","A"),("case","wrong"),("revision","stale")):
            self.assertEqual(check(ok[:-1]+[dict(ok[-1],**{key:value})]),"REJECTED")
        self.assertEqual(receipt_status(ok,replace(self.job,due_s=20.),"M-017","B"),"SIGNED_LATE")
        self.assertEqual(receipt_status(ok,replace(self.job,permit_b=False),"M-017","B"),"REJECTED")


if __name__ == "__main__":
    unittest.main(verbosity=2)

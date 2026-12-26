"""When can an early view help? Deterministic planning exercise, not a performance test.
A policy sees only its own measurements. At P both methods have the same exact subroutine.
The extra opt-in early view consumes one of the same three queries. Each view reads one bit.
All observation costs, visibility and times are hypothetical. The archived distance rows
are static grid calculations, not samples from a real or simulated robot.
"""
from dataclasses import dataclass, replace, asdict
from itertools import product
import argparse
import json
import math
import sys
from policy import Job, load_table, choose, observed, decide


@dataclass(frozen=True)
class Setting:
    case: str = "gates_65"
    due: float = 200.
    to_P: float = 30.
    early: tuple = (9.,9.,4.)
    at_P: tuple = (5.,5.,24.)
    early_life: float = 600.
    passive: str = ""   # facts automatically learned on arrival by both policies
    budget: int = 3


def after_approach(s, job, action, read):
    """read is a callback exposing just the requested observation."""
    t=s.to_P
    remaining=s.budget
    obs=[]
    if action:
        cost=s.early["XYZ".index(action)]
        stamp=s.to_P*.5+cost
        t+=cost
        remaining-=1
        if stamp+s.early_life > t:
            obs.append(observed(job,action,read(action),stamp,stamp+s.early_life))
    for k in s.passive:
        obs.append(observed(job,k,read(k),t,t+600.))
    return t,tuple(obs),remaining


def optimize(s, table, job, allow_early):
    # Early actions are chosen before any observations are supplied. At most
    # one can be taken and no extra measurement budget is granted.
    costs=dict(zip(table.variables,s.at_P))
    best=None
    for action in [""]+([k for k in table.variables if k not in s.passive]
                     if allow_early and s.budget>0 else []):
        keys=action+s.passive
        branches=[]
        for assignment in product((0,1),repeat=len(keys)):
            visible=dict(zip(keys,assignment))
            t,obs,budget=after_approach(s,job,action,visible.__getitem__)
            plan=choose(table,job,t,obs,costs=costs,budget=budget)
            branches.append((plan.expected_suggest_rate,t-s.to_P+plan.expected_probe_s))
        candidate=(sum(p for p,c in branches)/len(branches),
                  -sum(c for p,c in branches)/len(branches), action)
        if best is None or candidate[:2] > best[:2]:
            best=candidate
    return best


def evaluate(s, early):
    table=load_table(s.case)
    assert table.variables=="XYZ"
    job=Job(s.case,table.revision,"timing-exercise",s.due)
    predicted,neg_cost,first=optimize(s,table,job,early)
    count=cost=0
    # Here, and only after policy construction, each world supplies an
    # observation as the policy visits the associated viewpoint.
    for bits in table.distances:
        world=dict(zip(table.variables,map(int,bits)))
        now,obs,budget=after_approach(s,job,first,world.__getitem__)
        while True:
            costs=dict(zip(table.variables,s.at_P))
            action=choose(table,job,now,obs,costs=costs,budget=budget).first
            if not action.startswith("CHECK_"):
                break
            key=action[-1]
            now+=costs[key]
            obs+=(observed(job,key,world[key],now,now+600.),)
            budget-=1
        assert 0<=budget<=s.budget
        if action=="SUGGEST_A":
            prediction=decide(table,job,now,obs)
            length=table.distances[bits][0]
            assert length is not None
            actual=now+job.loading_s+length/job.speed_mps+job.receipt_s
            assert actual<=prediction.estimated_finish_s+1e-8 and prediction.estimated_finish_s<=job.due_s
            count+=1
        cost+=now-s.to_P
    assert count==8*predicted and math.isclose(cost,-8*neg_cost,abs_tol=1e-8)
    return dict(approach="EARLY_"+first if first else "DIRECT_P",
                timely_A_suggestions_out_of_8=count,mean_extra_s=cost/8)


def contrast(s):
    late,early=evaluate(s,False),evaluate(s,True)
    def value(row):
        return row["timely_A_suggestions_out_of_8"],-round(row["mean_extra_s"],8)
    assert value(early)>=value(late) # the optional policy includes the late policy
    return dict(settings=asdict(s),only_at_P=late,early_optional=early)


def study():
    base=Setting()
    cases={str(t):contrast(replace(base,due=t)) for t in (180,190,195,200,210,215,220,240)}
    controls={
        "same_cost":contrast(replace(base,early=base.at_P)),
        "lost_before_P":contrast(replace(base,early_life=10.)),
        "Z_passively_visible_at_P":contrast(replace(base,passive="Z")),
        "empty_geometry":contrast(replace(base,case="gates_45")),
        "intermediate_geometry":contrast(replace(base,case="gates_60"))}
    for r in controls.values():
        assert r["early_optional"]==r["only_at_P"]
    equal=where_better=0
    # Sensitivity on every whole-second deadline in a declared interval.
    better=[]
    for t in range(175,251):
        r=contrast(replace(base,due=t))
        delta=r["early_optional"]["timely_A_suggestions_out_of_8"]-r["only_at_P"]["timely_A_suggestions_out_of_8"]
        assert delta>=0
        if delta:
            better.append(t)
            where_better+=1
        else:
            equal+=1
    return dict(scope="Synthetic sensitivity only. Fixed approach time, perfect single-bit views, "
                 "static independent uniform worlds. Compared quantity is a supported destination "
                 "suggestion, not a signed delivery. Early is an expanded action set.",
                 worlds=8,cases=cases,controls=controls,
                 sweep=dict(interval_s=[175,250],improved_count=where_better,
                            equal_count=equal,improved_deadlines_s=better))


def positive(s):
    value=float(s)
    if not math.isfinite(value) or value<=0:
        raise argparse.ArgumentTypeError("expected a finite positive number of seconds")
    return value


def triple(s):
    data=tuple(positive(t) for t in s.split(","))
    if len(data)!=3:
        raise argparse.ArgumentTypeError("provide three positive times for X,Y,Z")
    return data


def cli():
    if len(sys.argv)==1:
        return study()
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--case",choices=("gates_45","gates_60","gates_65"),default="gates_65")
    p.add_argument("--due",type=positive,default=200.,help="deadline in seconds, within the 600 s evidence window")
    p.add_argument("--to-p",type=positive,default=30.,help="regular travel to P, in seconds")
    p.add_argument("--early",type=triple,default=(9.,9.,4.),help="approach detour in seconds per X,Y,Z")
    p.add_argument("--at-p",type=triple,default=(5.,5.,24.),help="round trip from P in seconds per X,Y,Z")
    p.add_argument("--budget",type=int,choices=(0,1,2,3),default=3)
    p.add_argument("--passive",default="",help="e.g. XZ for a free X and Z observation at P")
    a=p.parse_args()
    if not set(a.passive)<=set("XYZ") or len(set(a.passive))!=len(a.passive):
        p.error("passive facts must be a subset of XYZ with no repetitions")
    if a.due>=600:
        p.error("this static example assumes a deadline shorter than its 600 s evidence lifetime")
    setting=Setting(case=a.case,due=a.due,to_P=a.to_p,early=a.early,at_P=a.at_p,
                    passive=a.passive,budget=a.budget)
    return dict(scope="Static eight-world timing exercise. Suggestions only.",**contrast(setting))


if __name__=="__main__":
    print(json.dumps(cli(),indent=2,allow_nan=False))

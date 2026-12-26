"""Black-box gate for H01. Normal mode imports future source only.
--reference checks the harness on the archived toy and cannot pass the delivery gate.
"""
import argparse
import copy
import importlib
import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = ROOT / "docs/handoff_technical_plan_20261226/offline"
SRC = ROOT / "src/rm_handoff"
MODELS = json.loads((ARCHIVE / "models.json").read_text())["tables"]


def request(name, bits, permit=0, ready=0, due=240, ttl=600, costs=None, budget=3):
    raw = MODELS[name]
    variables = raw["variables"]
    assert len(bits) == len(variables)
    return dict(model=dict(variables=variables, distances=copy.deepcopy(raw["distances"])),
                now_s=0, due_s=due, speed_mps=.4, load_s=6, sign_s=4, budget=budget,
                permit_b_until_s=permit, ready_b_until_s=ready,
                costs_s=dict(zip(variables,costs or [1]*len(variables))),
                facts={k:[int(v),0,ttl] for k,v in zip(variables,bits) if v!="?"})


def archived(r):
    import policy as p
    tab=p.Table("test","rev",**r["model"])
    job=p.Job("test","rev","session",r["due_s"],r["permit_b_until_s"]>0,
              r["permit_b_until_s"],r["ready_b_until_s"],r["speed_mps"],r["load_s"],r["sign_s"])
    facts=tuple(p.observed(job,k,*values) for k,values in r["facts"].items())
    d=p.decide(tab,job,r["now_s"],facts)
    plan=p.choose(tab,job,r["now_s"],facts,costs=r["costs_s"],budget=r["budget"])
    return dict(decision=d.action,first=plan.first,finish_s=d.estimated_finish_s)


def verify(fn):
    calls=0
    def check(r,expected,first=None,finish=None):
        nonlocal calls
        before=copy.deepcopy(r)
        out=fn(r)
        assert r==before, "modified input"
        assert isinstance(out,dict) and {"decision","first","finish_s"}<=out.keys(),out
        assert out["decision"]==expected,(r,out,expected)
        if expected!="NEED_EVIDENCE":
            assert out["first"]==expected,(r,out)
        elif first:
            assert out["first"]==first,(r,out,first)
        if finish is None:
            assert out["finish_s"] is None,(r,out)
        else:
            assert type(out["finish_s"]) in (float,int) and math.isclose(out["finish_s"],finish,abs_tol=1e-6,rel_tol=0),(r,out,finish)
        calls+=1
    # Exhaustive independent oracle on static tables with ample time.
    for name,raw in MODELS.items():
        for bits in itertools.product("01?",repeat=len(raw["variables"])):
            rows=[row for key,row in raw["distances"].items() if all(
                b=="?" or b==x for x,b in zip(key,bits))]
            for permit,ready in itertools.product((0,500),repeat=2):
                r=request(name,bits,permit,ready)
                a,b=zip(*rows)
                if None not in a:
                    check(r,"SUGGEST_A",finish=10+max(a)/.4)
                elif any(x is not None for x in a):
                    check(r,"NEED_EVIDENCE")
                elif all(x is None for x in b):
                    check(r,"HOLD_NO_ROUTE")
                elif not permit:
                    check(r,"HOLD_NO_PERMISSION")
                elif not ready:
                    check(r,"HOLD_B_NOT_READY")
                elif None not in b:
                    check(r,"SUGGEST_B",finish=10+max(b)/.4)
                else:
                    check(r,"NEED_EVIDENCE")
    assert calls==372
    check(request("drum_60","1",100,90,30),"HOLD_LATE_A")
    check(request("drum_60","0",100,15),"HOLD_B_NOT_READY")
    check(request("drum_60","0",15,100),"HOLD_NO_PERMISSION")
    check(request("drum_60","1",ttl=20),"NEED_EVIDENCE","CHECK_D")
    check(request("drum_60","?",budget=0),"NEED_EVIDENCE","DEFER")
    check(request("gates_65","???"),"NEED_EVIDENCE","CHECK_Z")
    check(request("gates_65","???",costs=[1,1,5]),"NEED_EVIDENCE","CHECK_X")
    check(request("gates_65","???",budget=1),"NEED_EVIDENCE","DEFER")
    # Change geometry labels, time and speed independently of archived cases.
    r=request("drum_60","?",100,90)
    r.update(model=dict(variables="Q",distances={"0":[None,2],"1":[6,1]}),
             facts={"Q":[0,2,21]},now_s=4,due_s=18,speed_mps=.5,costs_s={"Q":1})
    check(r,"SUGGEST_B",finish=18)
    check(dict(r,ready_b_until_s=18),"HOLD_B_NOT_READY")
    check(dict(r,facts={"Q":[0,2,18]}),"NEED_EVIDENCE","DEFER")
    check(dict(r,facts={"Q":[1,2,100]},due_s=40),"SUGGEST_A",finish=26)
    check(dict(r,now_s=18),"HOLD_DEADLINE")
    bad=[dict(r,speed_mps=0),dict(r,due_s=float("nan")),dict(r,budget=-1),
         dict(r,facts={"Q":[0,5,80]}),dict(r,facts={"Q":[True,1,70]}),
         dict(r,facts={"T":[0,2,21]}),dict(r,costs_s={"Q":0}),
         dict(r,model=dict(variables="Q",distances={"0":[1,2],"1":[None,1]}))]
    for x in bad:
        try:
            fn(x)
        except ValueError:
            continue
        raise AssertionError("invalid request was accepted: "+repr(x))
    return calls,len(bad)


if __name__=="__main__":
    if not __debug__:
        raise SystemExit("Do not disable test assertions")
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference",action="store_true")
    args=parser.parse_args()
    if args.reference:
        sys.path.insert(0,str(ARCHIVE))
        run=archived
    else:
        path=SRC/"rm_handoff/offline_api.py"
        if not path.is_file():
            print("H01 NOT IMPLEMENTED: missing "+str(path),file=sys.stderr)
            sys.exit(2)
        sys.path.insert(0,str(SRC))
        mod=importlib.import_module("rm_handoff.offline_api")
        assert Path(mod.__file__).resolve()==path.resolve()
        run=mod.evaluate
    positive,negative=verify(run)
    label="REFERENCE_ONLY" if args.reference else "H01_CORE_OK"
    print(label,positive,"valid inputs,",negative,"invalid inputs")


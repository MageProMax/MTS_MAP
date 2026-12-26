"""Read-only examples. Run with Python 3.10+ from any working directory."""
from dataclasses import asdict, replace
import argparse
import json
from policy import Job, load_table, observed, choose, decide, receipt_status


def output_values(data):
    """Round only for display. Decision and validity comparisons use raw times."""
    if isinstance(data, dict):
        return {k: output_values(v) for k, v in data.items()}
    if isinstance(data, (tuple, list)):
        return [output_values(v) for v in data]
    return round(data, 9) if isinstance(data, float) else data


def job_for(table):
    return Job(table.name, table.revision, "example-session", 240.)


def event_sequence(job, destination, times=(6.,7.,18.,22.)):
    return [dict(kind=k, time_s=t, order="M-017", case=job.case, revision=job.revision,
                 destination=destination, session=job.session)
            for k,t in zip(("LOAD_CONFIRMED","PROFILE_ACK","ARRIVED_STOPPED","SIGNED"),times)]


def run():
    table = load_table("drum_60")
    job = replace(job_for(table), permit_b=True, permit_until_s=300., ready_b_until_s=300.)
    open_d = (observed(job,"D",1,0.,120.),)
    blocked = (observed(job,"D",0,0.,120.),)
    short = (observed(job,"D",1,0.,20.),)
    samples = [
        ("D_free",job,open_d),
        ("D_present_authorized_B",job,blocked),
        ("D_present_no_permission",replace(job,permit_b=False),blocked),
        ("D_present_no_receiving_confirmation",replace(job,ready_b_until_s=0.),blocked),
        ("D_present_receiving_confirmation_will_expire",replace(job,ready_b_until_s=15.),blocked),
        ("D_unknown",job,()),
        ("D_free_but_expires_before_use",job,short),
        ("A_late_even_though_B_fits",replace(job,due_s=30.),open_d)]
    terminal = {name:asdict(decide(table,order,0.,facts)) for name,order,facts in samples}
    signed = event_sequence(job,"B")
    receipts = {name:receipt_status(events,job,"M-017","B") for name,events in [
        ("arrival_no_signature",signed[:-1]), ("complete",signed),
        ("wrong_recipient",signed[:-1]+[dict(signed[-1], destination="A")])]}
    gate_results = {}
    for suffix in ("45","60","65"):
        gates = load_table("gates_"+suffix)
        task = job_for(gates)
        gate_results[suffix] = {
            "equal_cost":asdict(choose(gates,task,0.)),
            "far_cost_5":asdict(choose(gates,task,0.,costs=dict(X=1,Y=1,Z=5))),
            "one_query":asdict(choose(gates,task,0.,budget=1))}
    return dict(scope="Offline model only. Equal binary prior, fixed distances, no robot, no sensor data. "
                      "Expected rates refer to suggestions under stipulated models only.",
                assumptions=dict(start_at_P_s=0, speed_mps=job.speed_mps, load_s=job.loading_s,
                                 receipt_s=job.receipt_s, normal_deadline_s=job.due_s),
                drum=terminal, receipt_check=receipts, gates=gate_results)


def cli():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("drum_45","drum_60","gates_45","gates_60","gates_65",
                                            "barrier_45","barrier_60"))
    parser.add_argument("--facts", help="1 absent, 0 present, ? unknown, in table order")
    parser.add_argument("--costs", help="comma-separated positive seconds per observation")
    parser.add_argument("--budget",type=int,default=3)
    parser.add_argument("--due",type=float,default=240.)
    parser.add_argument("--known-ttl",type=float,default=600.)
    parser.add_argument("--new-ttl",type=float,default=600.)
    parser.add_argument("--permit-b-until",type=float,default=0.)
    parser.add_argument("--ready-b-until",type=float,default=0.)
    args = parser.parse_args()
    if args.case is None:
        return run()
    table = load_table(args.case)
    bits = args.facts if args.facts is not None else "?"*len(table.variables)
    if len(bits)!=len(table.variables) or set(bits)-set("01?"):
        parser.error("provide one of 0, 1, ? for each of "+table.variables)
    try:
        costs = ([1.]*len(bits) if args.costs is None else
                 [float(x) for x in args.costs.split(",")])
        if len(costs)!=len(bits):
            parser.error("provide one query cost for each of "+table.variables)
        job = replace(job_for(table),due_s=args.due,permit_b=args.permit_b_until>0,
                      permit_until_s=args.permit_b_until, ready_b_until_s=args.ready_b_until)
        obs = tuple(observed(job,k,int(b),0.,args.known_ttl)
                    for k,b in zip(table.variables,bits) if b!="?")
        return dict(case=table.name, facts=dict(zip(table.variables,bits)),
                    scope="Offline example. Suggestions only. No ROS or actuation.",
                    now=asdict(decide(table,job,0.,obs)),
                    next=asdict(choose(table,job,0.,obs,costs=dict(zip(table.variables,costs)),
                                       budget=args.budget,ttl_s=args.new_ttl)))
    except ValueError as error:
        parser.error(str(error))


if __name__=="__main__":
    print(json.dumps(output_values(cli()),indent=2,ensure_ascii=False,allow_nan=False))

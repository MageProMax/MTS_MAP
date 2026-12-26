"""Finite offline reference only. No ROS, actuators, hardware authorizations or network.
A belief is a partial assignment of known binary facts, where 1 = object absent.
Only monotone obstacle-removal tables with all combinations are allowed.
"""
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
import json
import math
from pathlib import Path


def number(t):
    return type(t) in (int, float) and math.isfinite(t) and t >= 0


@dataclass(frozen=True)
class Table:
    name: str
    revision: str
    variables: str
    distances: dict

    def __post_init__(self):
        n = len(self.variables)
        if not 1 <= n <= 4 or len(set(self.variables)) != n:
            raise ValueError("expected 1..4 distinct binary facts")
        if set(self.distances) != {"".join(row) for row in product("01", repeat=n)}:
            raise ValueError("missing or extraneous world")
        for world, pair in self.distances.items():
            if len(pair) != 2 or any(v is not None and not number(v) for v in pair):
                raise ValueError("invalid distances")
            for i, value in enumerate(world):
                if value == "0":
                    after = self.distances[world[:i]+"1"+world[i+1:]]
                    if any(a is not None and (b is None or b > a+1e-6) for a,b in zip(pair,after)):
                        raise ValueError("removing an obstacle made a route worse")

    def bounds(self, known):
        # These extreme worlds are in the model by construction. A path
        # feasible in the most obstructed world works in every remaining one.
        low = "".join(str(known.get(k,0)) for k in self.variables)
        high = "".join(str(known.get(k,1)) for k in self.variables)
        return self.distances[low], self.distances[high]


def load_table(name):
    public = json.loads(Path(__file__).with_name("models.json").read_text(encoding="utf-8"))
    data = public["tables"][name]
    return Table(name, public["revision"], data["variables"], data["distances"])


@dataclass(frozen=True)
class Job:
    case: str
    revision: str
    session: str
    due_s: float
    permit_b: bool = False
    permit_until_s: float = 0.
    ready_b_until_s: float = 0.
    speed_mps: float = .4
    loading_s: float = 6.
    receipt_s: float = 4.

    def __post_init__(self):
        if not all(isinstance(x,str) and x for x in (self.case,self.revision,self.session)):
            raise ValueError("missing binding")
        if type(self.permit_b) is not bool or not all(number(x) for x in (
            self.due_s,self.permit_until_s,self.ready_b_until_s,self.speed_mps,
            self.loading_s,self.receipt_s)) or self.speed_mps <= 0:
            raise ValueError("invalid authorization, speed or time")


@dataclass(frozen=True)
class Observation:
    variable: str
    absent: int
    observed_s: float
    expires_s: float
    case: str
    revision: str
    session: str


def observed(job, variable, absent, stamp, expires):
    return Observation(variable, absent, stamp, expires, job.case, job.revision, job.session)


@dataclass(frozen=True)
class Decision:
    action: str
    evidence: str = ""
    estimated_finish_s: float | None = None


def validate(table, job, now, obs):
    if not number(now) or (job.case,job.revision) != (table.name,table.revision):
        raise ValueError("time or model binding mismatch")
    seen = set()
    for x in obs:
        if (x.case,x.revision,x.session) != (job.case,job.revision,job.session):
            raise ValueError("observation binding mismatch")
        if (not isinstance(x.variable,str) or len(x.variable)!=1 or x.variable not in table.variables
                or x.variable in seen or type(x.absent) is not int or x.absent not in (0,1)):
            raise ValueError("single current observation per variable required")
        if (not number(x.observed_s) or not number(x.expires_s)
                or x.observed_s > now or x.expires_s <= x.observed_s):
            raise ValueError("invalid observation time")
        seen.add(x.variable)


def decide(table, job, now, obs=()):
    """Sufficient conditions at P. Combined validity is checked through the
    conservative predicted receipt, stricter than checking individual ETAs.
    Suggestions alone do not authorize loading or motion.
    """
    validate(table, job, now, obs)
    if now >= job.due_s:
        return Decision("HOLD_DEADLINE")
    def finish(metres):
        return now+job.loading_s+metres/job.speed_mps+job.receipt_s

    # Ignore facts already expired. At each later expiry boundary, drop
    # the affected facts and re-evaluate the two extreme assignments.
    live = [x for x in obs if now < x.expires_s]
    while True:
        known = {x.variable:x.absent for x in live}
        support = ",".join(f"{k}={known[k]}" for k in sorted(known))
        (a_max,b_max),(a_min,b_min) = table.bounds(known)
        until = min((x.expires_s for x in live), default=math.inf)
        if a_max is not None:
            end = finish(a_max)
            if end <= job.due_s and end < until:
                return Decision("SUGGEST_A",support,end)
            if finish(a_min) > job.due_s and job.due_s < until:
                return Decision("HOLD_LATE_A",support)
        elif a_min is None:
            # No A route even with every unmeasured obstacle absent.
            if b_min is None:
                return Decision("HOLD_NO_ROUTE",support)
            if not job.permit_b or job.permit_until_s <= now:
                return Decision("HOLD_NO_PERMISSION",support)
            if job.ready_b_until_s <= now:
                return Decision("HOLD_B_NOT_READY",support)
            if b_max is not None:
                end = finish(b_max)
                if end <= job.due_s and end < min(until,job.permit_until_s,job.ready_b_until_s):
                    return Decision("SUGGEST_B",support,end)
                if finish(b_min) > job.due_s and job.due_s < until:
                    return Decision("HOLD_LATE_B",support)
                if finish(b_min) >= job.permit_until_s:
                    return Decision("HOLD_NO_PERMISSION",support)
                if finish(b_min) >= job.ready_b_until_s:
                    return Decision("HOLD_B_NOT_READY",support)
        if not live:
            return Decision("NEED_EVIDENCE")
        live = [x for x in live if x.expires_s > until]


@dataclass(frozen=True)
class Plan:
    first: str
    expected_suggest_rate: float
    expected_probe_s: float


def choose(table, job, now, obs=(), *, costs=None, ttl_s=600., budget=3):
    """Finite perfect binary queries, equal branch probabilities, one per fact.
    A probe starts and ends at P. Inputs are visible observations only.
    First maximize on-time suggestion probability, then minimize mean probe time.
    This is NOT a sensor simulation, motion planner or real success estimate.
    """
    costs = dict.fromkeys(table.variables,1.) if costs is None else dict(costs)
    if set(costs)!=set(table.variables) or not all(number(t) and t>0 for t in costs.values()):
        raise ValueError("one positive cost for each variable")
    if type(budget) is not int or not 0<=budget<=4 or not number(ttl_s) or ttl_s<=0:
        raise ValueError("invalid budget or lifetime")
    validate(table, job, now, obs)

    @lru_cache(None)
    def search(t, facts, asked):
        terminal = decide(table,job,t,facts)
        if terminal.action != "NEED_EVIDENCE":
            return Plan(terminal.action, float(terminal.action in ("SUGGEST_A","SUGGEST_B")), 0.)
        best = Plan("DEFER",0.,0.)
        if len(asked) >= budget:
            return best
        for k in table.variables:
            after = t+costs[k]
            if k in asked or after >= job.due_s:
                continue
            old = next((x for x in facts if x.variable == k), None)
            if old and old.expires_s > job.due_s:
                continue
            # In this static toy, any still-live observation agrees with a
            # repeated measurement. After expiry, use the stipulated flat prior.
            branches = [old.absent] if old and old.expires_s > after else [0,1]
            rest = tuple(x for x in facts if x.variable != k)
            outcomes = [search(after,rest+(observed(job,k,bit,after,after+ttl_s),),asked+k)
                        for bit in branches]
            p = sum(x.expected_suggest_rate for x in outcomes)/len(outcomes)
            cost = costs[k]+sum(x.expected_probe_s for x in outcomes)/len(outcomes)
            if (p,-cost) > (best.expected_suggest_rate,-best.expected_probe_s):
                best = Plan("CHECK_"+k,p,cost)
        return best
    return search(now, tuple(obs), "")


def receipt_status(events, job, order_id, selected):
    """Check a compact synthetic event sequence, after an external authorization.
    Inputs here do not authenticate the sender. Production must verify provenance.
    """
    if selected not in ("A","B") or not isinstance(order_id,str) or not order_id:
        raise ValueError("missing prior decision")
    required = ("LOAD_CONFIRMED","PROFILE_ACK","ARRIVED_STOPPED","SIGNED")
    last = -1.
    if len(events) > len(required):
        return "REJECTED"
    for event,kind in zip(events,required):
        if not isinstance(event,dict) or event.get("kind") != kind:
            return "REJECTED"
        t = event.get("time_s")
        if not number(t) or t <= last:
            return "REJECTED"
        if any(event.get(k)!=v for k,v in dict(order=order_id,case=job.case,destination=selected,
                                             session=job.session,revision=job.revision).items()):
            return "REJECTED"
        if selected=="B" and (not job.permit_b or t>=min(job.permit_until_s,job.ready_b_until_s)):
            return "REJECTED"
        last = t
    if len(events) != len(required):
        return "INCOMPLETE"
    return "SIGNED_ON_TIME" if last <= job.due_s else "SIGNED_LATE"

from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from factory_coverage_verdict import coverage_verdict


def test_missing_region_cannot_pass_strict_acceptance():
    final=dict(state='SUCCEEDED',completed=['west'],coverage={
        'west':dict(complete=True,total_samples=680,covered_samples=646)})
    assert coverage_verdict(final,['west'])['coverage_requirement_met']
    verdict=coverage_verdict(final,['west','north'])
    assert not verdict['coverage_requirement_met']
    assert verdict['incomplete_regions']==['north']


def test_true_flag_cannot_override_counts_or_requested_threshold():
    survey=dict(complete=True,total_samples=680,covered_samples=645)
    final=dict(state='SUCCEEDED',completed=['west'],coverage={'west':survey})
    assert not coverage_verdict(final,['west'])['coverage_requirement_met']
    survey.update(covered_samples=646,required_fraction=.98)
    assert not coverage_verdict(final,['west'])['coverage_requirement_met']
    assert coverage_verdict({},['west'])['incomplete_regions']==['west']

"""Acceptance criteria for fixed-denominator factory surveys."""


def coverage_verdict(final,regions):
    """Check the requested set and actual counts even for interrupted runs."""
    surveys=final.get('coverage',{})
    incomplete=[]
    for rid in regions:
        survey=surveys.get(rid,{})
        total=survey.get('total_samples',0)
        covered=survey.get('covered_samples',0)
        if not (rid in final.get('completed',[]) and survey.get('complete')
                and 0<covered<=total and covered/total>=max(.95,survey.get('required_fraction',.95))):
            incomplete.append(rid)
    met=bool(regions) and not incomplete and final.get('state')=='SUCCEEDED' and not final.get('failed')
    return dict(coverage_requirement_met=met,incomplete_regions=incomplete)

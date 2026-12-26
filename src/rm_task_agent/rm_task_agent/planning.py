"""Evidence-bound output validation; model text never becomes executable code."""
import json
import re
from rm_semantic_navigation.grounding import select_evidence, region_signature


def catalog(response, map_id, now):
    if not response.get('ok') or response.get('map_id') != map_id:
        raise ValueError('no current semantic evidence for the selected map')
    if response.get('status') == 'invalid_alignment':
        fault = response.get('alignment_fault', {})
        state = 'fault latched' if fault.get('latched_fault') else 'not ready'
        residual = fault.get('position_residual_m')
        detail = f'; position residual={float(residual):.3f} m' if residual is not None else ''
        raise ValueError(f'semantic alignment {state}: '+
                         str(fault.get('reason', 'aligned scene unavailable'))[:256]+detail)
    if response.get('status') == 'stale':
        raise ValueError(f'semantic evidence expired: snapshot age={response.get("snapshot_age_s", "unknown")} s; '
                         'check /semantic_sim/alignment_status and /semantic_memory/status')
    if response.get('status') == 'no_snapshot':
        raise ValueError('no accepted semantic snapshot for the current map/session; '
                         'check /semantic_sim/alignment_status and /semantic_memory/status')
    if response.get('status') != 'ok':
        raise ValueError('no current semantic evidence for the selected map: '+str(response.get('status', 'unknown')))
    if len(response.get('results', [])) >= 50:
        raise ValueError('catalog truncated; cannot ensure unique target grounding')
    safe = {}
    for row in response.get('results', []):
        if row.get('kind') not in ('region', 'entity'):
            continue
        rid = row['fact']['id']
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', rid):
            continue
        try:
            selected = select_evidence(response, rid, map_id, now, row['kind'])
        except ValueError:
            continue
        if rid in safe:
            raise ValueError('region/entity ID collision in target catalog')
        safe[rid] = selected
    if not safe:
        raise ValueError('no safe static region available')
    return safe


def prompt_payload(instruction, rows, start, history):
    # No images, credentials, raw maps or coordinate polygons leave this process.
    evidence = [dict(region_id=rid, target_kind=r['kind'], label=r['fact'].get('label'), aliases=r['fact'].get('aliases', []),
        risk=r['fact'].get('risk'), traversability=r['fact'].get('traversability'), source=r.get('source'),
        observed_at=r['observed_at'], valid_until=r['valid_until'], evidence_id=r['evidence_id'])
        for rid, r in rows.items()]
    safe_history = {} if not history else dict(prior_task=history.get('prior_task'),
        failure_reason=history.get('failure_reason'), completed=[dict(
            action=c['step']['action'], region_id=c['step']['region_id'],
            evidence_id=c.get('evidence_id'), result=c.get('result')) for c in history.get('completed', [])],
        remaining_steps=[dict(action=s['action'], region_id=s['region_id']) for s in history.get('remaining_steps', [])])
    return dict(instruction=instruction, evidence=evidence,
                start_region_id=start['region_id'] if start else None, execution_history=safe_history)


def validate_plan(raw, rows, start):
    if not isinstance(raw, dict) or set(raw) != {'status', 'message', 'steps'}:
        raise ValueError('model output must contain exactly status, message, steps')
    if not isinstance(raw['message'], str) or len(raw['message']) > 500:
        raise ValueError('invalid plan explanation')
    if raw['status'] == 'clarify':
        if raw['steps'] != []:
            raise ValueError('clarification must not contain actions')
        return raw
    if raw['status'] != 'plan' or not isinstance(raw['steps'], list) or not 1 <= len(raw['steps']) <= 5:
        raise ValueError('plan requires 1..5 supported steps')
    for step in raw['steps']:
        if not isinstance(step, dict) or set(step) != {'action', 'region_id', 'evidence_id'}:
            raise ValueError('model may not specify coordinates, speed, tools or extra action fields')
        if step['action'] not in ('go_region', 'go_object', 'return_start'):
            raise ValueError('unsupported action')
        rid = step['region_id']
        if not isinstance(rid, str) or rid not in rows or step['evidence_id'] != rows[rid]['evidence_id']:
            raise ValueError('action must cite an exact retrieved region and evidence ID')
        expected_kind = 'entity' if step['action'] == 'go_object' else 'region'
        if rows[rid]['kind'] != expected_kind:
            raise ValueError('action does not match target evidence kind')
        if step['action'] == 'return_start' and (start is None or rid != start['region_id']):
            raise ValueError('return_start requires a safely captured start in a unique region')
    # Round trip prevents retaining references to mutable external data.
    return json.loads(json.dumps(raw, allow_nan=False))


def refresh_check(original, fresh, steps):
    for step in steps:
        rid = step['region_id']
        if rid not in fresh or region_signature(original[rid]) != region_signature(fresh[rid]):
            raise ValueError('planned region changed or is no longer safe; request a new plan')

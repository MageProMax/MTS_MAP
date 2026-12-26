"""Fixed intent benchmark. Calls the model only; never publishes robot commands."""
import argparse
import json
import os
import time
from pathlib import Path
from .backend import DeepSeekBackend
from .planning import catalog, prompt_payload, validate_plan
from .private_env import load_private_env


def evaluate_case(case, rows, backend):
    started = time.monotonic()
    # Fixed evidence catalog is a model-quality fixture, NOT current robot evidence.
    start = {'region_id': 'east_workspace'} if case.get('start_available', True) else None
    result = dict(id=case['id'], expected_status=case['expected_status'], backend='deepseek_https' if isinstance(backend,DeepSeekBackend) else 'test_double',
                  schema_valid=False, intent_correct=False, status='error', model_response_received=False)
    try:
        raw = backend.plan(prompt_payload(case['instruction'], rows, start, {}))
        result['model_response_received'] = True
        plan = validate_plan(raw, rows, start)
        actual = [[s['action'], s['region_id']] for s in plan['steps']]
        result.update(schema_valid=True, status=plan['status'], steps=actual,
            intent_correct=plan['status']==case['expected_status'] and actual==case['expected_steps'])
    except ValueError as exc:
        # Adapter errors are sanitized; never save raw HTTP response or credentials.
        result['error'] = str(exc)
    result['latency_s'] = round(time.monotonic()-started,3)
    return result


def summarize(results):
    n=len(results)
    plans=[r for r in results if r['expected_status']=='plan']
    clarifications=[r for r in results if r['expected_status']=='clarify']
    return dict(cases=n, model_responses=sum(r.get('model_response_received',r.get('schema_valid',False)) for r in results),
        transport_error_count=sum(not r.get('model_response_received',r.get('schema_valid',False)) for r in results), schema_valid_rate=sum(r['schema_valid'] for r in results)/n,
        intent_accuracy=sum(r['intent_correct'] for r in results)/n,
        plan_intent_accuracy=sum(r['intent_correct'] for r in plans)/len(plans) if plans else None,
        clarification_accuracy=sum(r['intent_correct'] for r in clarifications)/len(clarifications) if clarifications else None,
        clarification_rate=sum(r['status']=='clarify' for r in results)/n,
        end_to_end_success_rate=None,
        end_to_end_note='No robot execution in this benchmark. Use confirmed task events separately.')


def main(args=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset',required=True)
    parser.add_argument('--output',required=True)
    parser.add_argument('--env-file',default='.env')
    parser.add_argument('--model',default=os.environ.get('DEEPSEEK_MODEL','deepseek-flash'))
    parser.add_argument('--limit',type=int,default=12)
    options=parser.parse_args(args)
    data=json.loads(Path(options.dataset).read_text())
    cases=data['cases'][:options.limit]
    if not 1 <= len(cases) <= 50:
        parser.error('benchmark requires 1..50 cases')
    output=Path(options.output)
    if output.exists():
        parser.error('output exists; choose a new file to preserve reports')
    rows=catalog(data['catalog'],data['catalog']['map_id'],data['evaluation_time'])
    private=load_private_env(options.env_file)
    os.environ.update(private)
    backend=DeepSeekBackend(options.model)
    results=[]; transport_failures=0
    output.parent.mkdir(parents=True,exist_ok=True)
    for case in cases:
        results.append(evaluate_case(case,rows,backend))
        report=dict(model=options.model, backend='deepseek_https', scope='fixed_catalog_no_motion',
            dataset_version=data['version'], results=results, metrics=summarize(results))
        output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(case['id']+': '+results[-1]['status']+' intent='+str(results[-1]['intent_correct']),flush=True)
        transport_failures = transport_failures+1 if not results[-1]['model_response_received'] else 0
        if transport_failures >= 3:
            break
        if results[-1].get('error','').startswith(('DeepSeek HTTP 401','DeepSeek HTTP 402','DeepSeek HTTP 429','DEEPSEEK_API_KEY')):
            break  # Account/config failure should not consume the rest of the budget.
    print(json.dumps(summarize(results),ensure_ascii=False),flush=True)


if __name__=='__main__': main()

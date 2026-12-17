"""Aggregate all episodes (including failures) and evaluate language parsing."""
import argparse
import json
from pathlib import Path
import statistics
import time

from ament_index_python.packages import get_package_share_directory
from .semantics import QwenParser, parse_rules


def language_benchmark(cases,backend,model):
    parser=QwenParser(model) if backend in ('qwen','qwen_raw') else None
    rows=[]
    for case in cases:
        started=time.monotonic();result=None;error=None
        try:result=(parser.parse_raw(case['text']) if backend=='qwen_raw' else
                    parser.parse(case['text']) if parser else parse_rules(case['text'])).to_dict()
        except ValueError as exc:error=str(exc)
        correct=(result is None if case.get('reject') else
                 result is not None and result['color']==case['color'] and result['destination']==case['destination'])
        rows.append({'text':case['text'],'expected':case,'result':result,'error':error,
                     'correct':bool(correct),'latency_s':time.monotonic()-started})
    positives=[r for r in rows if not r['expected'].get('reject')]
    negatives=[r for r in rows if r['expected'].get('reject')]
    return {'backend':backend,'n':len(rows),'accuracy':sum(r['correct'] for r in rows)/len(rows),
            'positive_accuracy':sum(r['correct'] for r in positives)/len(positives),
            'reject_accuracy':sum(r['correct'] for r in negatives)/len(negatives),
            'mean_latency_s':statistics.mean(r['latency_s'] for r in rows),'rows':rows}


def aggregate(directory):
    rows=[]
    for path in sorted(Path(directory).rglob('result.json')):
        value=json.loads(path.read_text());value['result_file']=str(path);rows.append(value)
    successful=[row for row in rows if row.get('success')]
    mean=lambda key,source:statistics.mean(r[key] for r in source if key in r) if any(key in r for r in source) else None
    return {'episodes':len(rows),'successes':len(successful),
            'success_rate':len(successful)/len(rows) if rows else None,
            'mean_duration_s_all':mean('duration_s',rows),
            'mean_perception_error_m':mean('perception_error_m',rows),
            'mean_placement_error_m_successful':mean('placement_error_m',successful),
            'rows':rows}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--results',default=str(Path.home()/'tiago_course_ws/results/evaluation'))
    parser.add_argument('--output',default=str(Path.home()/'tiago_course_ws/results/summary.json'))
    parser.add_argument('--language',choices=['none','rules','qwen','both'],default='none')
    parser.add_argument('--model',default=str(Path.home()/'tiago_course_ws/models/qwen2.5-0.5b'))
    args=parser.parse_args()
    summary=aggregate(args.results)
    if args.language!='none':
        cases=json.loads((Path(get_package_share_directory('course_tiago'))/'config/language_cases.json').read_text())
        summary['language']=[language_benchmark(cases,backend,args.model) for backend in
                            (['rules','qwen_raw','qwen'] if args.language=='both' else [args.language])]
    path=Path(args.output);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k not in ['rows','language']},ensure_ascii=False,indent=2))
    for data in summary.get('language',[]):print(data['backend'],data['n'],data['accuracy'],data['mean_latency_s'])
    print('Saved',path)

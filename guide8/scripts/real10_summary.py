"""Aggregate independent static queries, never count untested gates as passes."""
import csv
import json
from collections import Counter
from pathlib import Path
from statistics import median

rows = []
for file in sorted(Path('.').glob('*-?/result.tsv')):
    with file.open() as stream:
        record, = csv.DictReader(stream, delimiter='\t')
    for key, value in record.items():
        if key not in ('reason', 'arm', 'stamp_ns'):
            record[key] = float(value) if key.endswith('_ms') else int(value)
    rows.append(record)
summary = dict(flight_authorized=False, static_only=True, model='direct',
               timing='cold single request, plan includes inference, geometry and MOCHA',
               arms={})
for arm in 'ABC':
    group = [r for r in rows if r['arm'] == arm]
    if not group or len(group)*3 != len(rows):
        raise ValueError('Incomplete A/B/C comparison')
    summary['arms'][arm] = dict(
        requests=len(group), reasons=dict(Counter(r['reason'] for r in group)),
        totals={k:sum(r[k] for r in group) for k in
                ('guides','reg_B','raw_B','guided','solved','passed','probes')},
        medians={k:median(r[k] for r in group) for k in group[0] if k.endswith('_ms')})
with open('comparison.csv','w') as stream:
    writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
Path('summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')

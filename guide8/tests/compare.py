"""Only the standard library is needed to check the C++ inference results."""
import sys,math,json
from pathlib import Path

expected=json.loads(Path(__file__).with_name('expected.json').read_text())
lines=[s.split() for s in sys.stdin if s.strip()]
if len(lines)!=4 or len(expected)!=4:raise SystemExit('incomplete inference output')
for i,(line,ref) in enumerate(zip(lines,expected)):
    mode='Direct' if i<2 else 'Memory'
    if line[:2]!=[mode,'frame='+str(5+i%2)] or len(line)!=26 or len(ref)!=24:
        raise SystemExit('unexpected model or shape')
    values=list(map(float,line[2:]))
    if not all(map(math.isfinite,values)):raise SystemExit('nonfinite')
    error=max(abs(x-y) for x,y in zip(values,ref))
    print(*line[:2], 'max_abs_m', error)
    if error>1e-4:raise SystemExit('reference mismatch')
print('GUIDE8_OFFLINE_OK')

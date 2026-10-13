import itertools,subprocess,hashlib,json
from pathlib import Path
r=Path(__file__).resolve().parent
values=[(1,1),(1,2),(2,1),(2,2),(0,0),(-1,1),(1,-1)]
cases=[[]]+[list(c) for n in range(1,5) for c in itertools.product(values,repeat=n)]
def valid(x):return x[0]>=0 and x[1]>=0
def dom(a,b):return valid(a) and valid(b) and a[0]<b[0] and a[1]<b[1]
def solve(s):
    if not s or not valid(s[0]):return -1
    eligible=[i for i in range(1,len(s)) if dom(s[i],s[0])]
    winners=[i for i in eligible if all(i==j or dom(s[i],s[j]) for j in eligible)]
    assert len(winners)<2
    return winners[0] if winners else -1
text=str(len(cases))+'\n'+'\n'.join(str(len(s))+' '+' '.join(str(v) for a in s for v in a) for s in cases)+'\n'
a=subprocess.run([str(r/'selector_probe')],input=text,text=True,capture_output=True,check=True);got=list(map(int,a.stdout.splitlines()));assert len(got)==len(cases)
for s,g in zip(cases,got):assert g==solve(s),(s,g,solve(s))
result={'status':'PASS','enumerated_score_sets':len(cases),'up_to_trials':4,'values_include':'strict dominance, ties, tradeoffs, zero costs, invalid negative costs','helper_sha256':hashlib.sha256((r.parent/'source/module/tracker/association_transaction.hpp').read_bytes()).hexdigest()}
(r/'SELECTOR_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print(result)

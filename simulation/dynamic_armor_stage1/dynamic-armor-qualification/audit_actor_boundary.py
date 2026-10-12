#!/usr/bin/env python3
"""Read-only AST audit of the integrated dynamic runner's source boundary."""
from pathlib import Path
import argparse,ast,hashlib,json

def assignment(tree,name):
    results=[]
    for n in ast.walk(tree):
        if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id==name for t in n.targets):
            results.append(n.value)
    return results

def main():
    p=argparse.ArgumentParser();p.add_argument('--baseline-runner',type=Path,required=True)
    p.add_argument('--dynamic-runner',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    if a.out.exists():raise SystemExit('Refuse to overwrite boundary evidence')
    bt=ast.parse(a.baseline_runner.read_text());dt=ast.parse(a.dynamic_runner.read_text())
    fields={}
    for name in ('frame','packet'):
        b=assignment(bt,name);d=assignment(dt,name)
        assert len(b)==len(d)==1,(name,len(b),len(d))
        assert ast.dump(b[0],include_attributes=False)==ast.dump(d[0],include_attributes=False),name+' source payload changed'
        assert isinstance(d[0],ast.Call) and isinstance(d[0].func,ast.Name) and d[0].func.id=='dict'
        fields[name]=[x.arg for x in d[0].keywords]
    parents={child:parent for parent in ast.walk(dt) for child in ast.iter_child_nodes(parent)}
    calls=[n for n in ast.walk(dt) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='dynamic_snapshot']
    assert len(calls)==1
    for call in calls:
        node=call;safe=False
        while node in parents:
            node=parents[node]
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='log':
                assert isinstance(node.args[0],ast.Name) and node.args[0].id=='truthlog'
                safe=True;break
        assert safe,'Dynamic truth is not confined to an evaluator log expression'
    sends=[n for n in ast.walk(dt) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and isinstance(n.func.value,ast.Name) and n.func.value.id=='client' and n.func.attr=='control']
    assert len(sends)==1 and len(sends[0].args)==1 and isinstance(sends[0].args[0],ast.Name) and sends[0].args[0].id=='packet'
    report=dict(schema='rmcs-dynamic-native-boundary-ast-v1',status='PASS_STATIC_CODE_AUDIT',
        frame_and_packet_constructs_ast_identical_to_frozen_baseline=True,
        source_envelope_fields=fields,dynamic_snapshot_call_count=1,
        dynamic_snapshot_only_inside_truthlog=True,client_control_uses_only_packet=True,
        baseline_runner_sha256=hashlib.sha256(a.baseline_runner.read_bytes()).hexdigest(),
        dynamic_runner_sha256=hashlib.sha256(a.dynamic_runner.read_bytes()).hexdigest(),
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        limitations=['Read-only static boundary audit, not native protocol execution or sandbox/filesystem isolation proof.',
                     'Any later runner edit invalidates the recorded dynamic runner hash and requires re-audit.',
                     'Runtime actor requests and delivered camera bytes must be retained and audited during actual source episodes.'])
    a.out.write_text(json.dumps(report,indent=2,sort_keys=True)+'\n');print(json.dumps(report))

if __name__=='__main__':main()

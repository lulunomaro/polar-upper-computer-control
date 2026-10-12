from pathlib import Path
import json,subprocess,time,hashlib,difflib
R=Path(__file__).resolve().parent;B=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';src=B/'candidate/src/module/detector/armor_detection.cpp';s=src.read_text();old=s
s=s.replace('const auto* data = tensor.data<precision_type>();','const auto* data = tensor.data<precision_type>();\n            float diagnostic_max=-1.f; result_type diagnostic_top{};')
s=s.replace('line.confidence() = util::sigmoid(line.confidence());','line.confidence() = util::sigmoid(line.confidence());\n                if(line.confidence()>diagnostic_max){diagnostic_max=line.confidence();diagnostic_top=line;}')
needle='cv::dnn::NMSBoxes(boxes, scores, score_threshold, nms_threshold, kept_points);'
s=s.replace(needle,needle+'''
            const auto diagnostic_armor=cast_to_armor_result(diagnostic_top);
            std::fprintf(stderr,"[NEAR20_DETECTOR] rows=%zu cols=%zu max_conf=%.9g min_conf=%.9g score_threshold=%.9g above_min=%zu nms_kept=%zu top_genre=%d top_color=%d scale=%.9g roi_x=%.9g roi_y=%.9g top_corners=[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g]\\n",rows,cols,diagnostic_max,min_confidence,score_threshold,parsed_results.size(),kept_points.size(),static_cast<int>(diagnostic_armor.genre),static_cast<int>(diagnostic_armor.color),adapt_scaling,roi_offset.x,roi_offset.y,diagnostic_armor.tl.x,diagnostic_armor.tl.y,diagnostic_armor.tr.x,diagnostic_armor.tr.y,diagnostic_armor.br.x,diagnostic_armor.br.y,diagnostic_armor.bl.x,diagnostic_armor.bl.y);
''')
(R/'armor_detection_trace.cpp').write_text(s);(R/'DETECTOR_TRACE.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),fromfile=str(src),tofile='armor_detection_trace.cpp')))
cmd=next(x['arguments']for x in json.loads((B/'build/candidate/compile_commands.json').read_text())if x['file']==str(src));cmd=[str(R/'armor_detection_trace.cpp')if x==str(src)else x for x in cmd];cmd.insert(1,'-I'+str(src.parent));cmd[cmd.index('-o')+1]=str(R/'armor_detection_trace.o');m=json.loads((R/'BUILD_MANIFEST.json').read_text());link=m['commands'][1]['command'];orig=str(B/'build/candidate/candidate__src__module__detector__armor_detection.cpp.o');assert orig in link;link=[str(R/'armor_detection_trace.o')if x==orig else x for x in link];link[link.index('-o')+1]=str(R/'native_single_trace');record=[]
for n,c in [('detector_trace_compile',cmd),('detector_trace_link',link)]:
 t=time.monotonic()
 with(R/(n+'.log')).open('x')as f:p=subprocess.run(c,stdout=f,stderr=f)
 record.append(dict(name=n,command=c,elapsed_s=time.monotonic()-t,exit=p.returncode))
 if p.returncode:raise SystemExit(n+' failed')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();(R/'DETECTOR_TRACE_BUILD.json').write_text(json.dumps({'commands':record,'files':{str(Path(x)):sha(x)for x in link if Path(x).is_file()},'source_sha256':sha(R/'armor_detection_trace.cpp'),'original_source_sha256':sha(src),'purpose':'pure observational top candidate/count logging, three frozen central frames only; native outputs compared byte-exact'},indent=2))
print('trace built')

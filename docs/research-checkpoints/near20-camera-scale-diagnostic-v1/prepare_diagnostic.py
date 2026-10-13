"""Pre-register four fixed detector-only transformations; never overwrite originals."""
from pathlib import Path
import json,hashlib,datetime,difflib,subprocess,time
R=Path(__file__).resolve().parent;S=R.parent/'near20-single-simulation-v1'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
source_keys=['frames/center20.png','frames/center50.png','SOURCE_FREEZE.json','config.yaml','armor_detection_trace.o','native_single_trace','main.cpp']
model=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/models/shenzhen-0526.onnx'
plan=dict(scope='Four transformed synthetic diagnostic images ONLY. Not raw-camera performance, physical pose, tracking or hardware qualification.',
 created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
 source_freeze_expected='64b3a7aa49284948c0e8be09998694be790fbcf9a171fe4fdb3fc1b83c72aa56',
 source_sha256={k:sha(S/k) for k in source_keys},model_sha256=sha(model),model_bytes=model.stat().st_size,
 output_resolution=[1440,1080],scale_center_source_xy=[701.3056440882832,564.5821718351237],
 interpolation='OpenCV INTER_LINEAR; warpAffine default inverse mapping of forward matrix [s,0,(1-s)*cx;0,s,(1-s)*cy]',
 outside_fill_bgr=[0,0,0],gray_background_bgr=[114,114,114],
 gray_mask='Only pixels exactly BGR (0,0,0) in 8-connected components touching any image boundary; never change nonzero foreground pixels',
 cases=[dict(name='center20_scale040_black',source='center20',scale=.4,background='black'),
        dict(name='center50_scale250_black',source='center50',scale=2.5,background='black'),
        dict(name='center20_scale100_gray',source='center20',scale=1.,background='gray'),
        dict(name='center20_scale040_gray',source='center20',scale=.4,background='gray')],
 inference_budget=4,backend='CPU',preprocessing='Unchanged source 640x640; 1440x1080 full frame -> 640x480 top-left with 160 bottom black rows',
 unchanged_thresholds=dict(min_confidence=.5,score_threshold=.7,nms_threshold=.3),
 measurements=['highest raw sigmoid confidence','above_min candidates','NMS kept candidates','2D detector results'],
 prohibited_claims=['transformed image is a 20cm physical capture','original K valid for transformed physical PnP','real user root cause proven','training-scale coverage known'])
assert plan['source_sha256']['SOURCE_FREEZE.json']==plan['source_freeze_expected']
(R/'PREREGISTRATION.json').open('x').write(json.dumps(plan,indent=2))
# Only wrapper translation unit changes. Reuse the exact existing detector trace object.
old=(S/'main.cpp').read_text();needle='                raw2d=detections.armors.size();'
assert old.count(needle)==1
new=old.replace(needle,needle+'''
                // Explicit detector-only diagnostic exit: transformed pixels are not
                // a physical calibrated camera observation. No PnP/tracker/control.
                if (request["detector_only"] && request["detector_only"].as<bool>()) {
                    return std::string("{\\\"status\\\":\\\"ok\\\",\\\"runner_identity\\\":\\\"rmcs-near20-detector-only-transform-diagnostic-v1\\\",\\\"pnp_executed\\\":false,\\\"tracker_executed\\\":false,\\\"detector_executed\\\":true,\\\"inference_calls\\\":")
                        + std::to_string(inference_calls) + ",\\\"raw2d\\\":" + std::to_string(raw2d) + ",\\\"armors2d\\\":" + diag2d + "}";
                }
''')
(R/'main_detector_only.cpp').open('x').write(new)
(R/'WRAPPER_ONLY.patch').open('x').write(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='frozen/main.cpp',tofile='diagnostic/main_detector_only.cpp')))
compile_cmd=json.loads((S/'BUILD_MANIFEST.json').read_text())['commands'][0]['command']
compile_cmd=[str(R/'main_detector_only.cpp') if x==str(S/'main.cpp') else str(R/'main_detector_only.o') if x==str(S/'main.o') else x for x in compile_cmd]
link=json.loads((S/'DETECTOR_TRACE_BUILD.json').read_text())['commands'][1]['command']
link=[str(R/'main_detector_only.o') if x==str(S/'main.o') else str(R/'detector_only') if x==str(S/'native_single_trace') else x for x in link]
records=[]
for name,cmd in [('compile',compile_cmd),('link',link)]:
 start=time.monotonic()
 with(R/(name+'.log')).open('x')as f:result=subprocess.run(cmd,stdout=f,stderr=f)
 records.append(dict(name=name,command=cmd,exit=result.returncode,elapsed_s=time.monotonic()-start))
 if result.returncode:raise RuntimeError(name+' failed')
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps(dict(commands=records,
 files={str(p):sha(p) for p in map(Path,link) if p.is_file()},
 source_sha256=sha(R/'main_detector_only.cpp'),production_changes=False,
 detector_object_reused_unchanged=sha(S/'armor_detection_trace.o')==plan['source_sha256']['armor_detection_trace.o']),indent=2))
print('Four cases registered; detector-only wrapper built')

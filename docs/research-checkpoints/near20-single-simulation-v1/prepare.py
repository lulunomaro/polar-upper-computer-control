from pathlib import Path
import json,hashlib,difflib
R=Path(__file__).resolve().parent;W=R.parent;B=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
s=(B/'main.cpp').read_text();old=s
s=s.replace('multi_ekf','single').replace('rmcs-sync-rebuild-v2','rmcs-near20-single-diagnostic-v1')
s=s.replace('std::string stats="null";', 'std::string stats="null"; std::string diag2d="[]",diag3d="[]";')
a='auto detections=detector.detect(image); detector_executed=true; ++inference_calls;'
b='''decltype(detector.detect(image)) detections{};
                if (request["diagnostic_armors"]) {
                    for (const auto& raw : request["diagnostic_armors"]) {
                        Armor2d a{}; a.genre=static_cast<DeviceId>(raw["genre"].as<int>());a.color=static_cast<ArmorColor>(raw["color"].as<int>());a.confidence=raw["confidence"].as<float>();
                        auto c=raw["corners"].as<std::array<std::array<float,2>,4>>();
                        a.tl={c[0][0],c[0][1]};a.tr={c[1][0],c[1][1]};a.br={c[2][0],c[2][1]};a.bl={c[3][0],c[3][1]};detections.armors.push_back(a);
                    }
                } else { detections=detector.detect(image); detector_executed=true; ++inference_calls; }
                std::ostringstream d2;d2<<"[";bool first2=true;
                for (const auto& a:detections.armors) { if(!first2)d2<<",";first2=false;
                    d2<<"{\\"genre\\":"<<static_cast<int>(a.genre)<<",\\"color\\":"<<static_cast<int>(a.color)<<",\\"confidence\\":"<<num(a.confidence)<<",\\"corners\\":[";
                    bool fc=true;for(const auto& p:std::array{a.tl,a.tr,a.br,a.bl}) {if(!fc)d2<<",";fc=false;d2<<"["<<num(p.x)<<","<<num(p.y)<<"]";}d2<<"]}";}
                d2<<"]";diag2d=d2.str();'''
assert a in s;s=s.replace(a,b)
s=s.replace('tracker->update_camera(iso);','''std::ostringstream d3;d3<<"[";bool first3=true;for(const auto& a:armors3d){if(!first3)d3<<",";first3=false;d3<<"{\\"id\\":"<<a.id<<",\\"translation\\":"<<vec(a.translation)<<"}";}d3<<"]";diag3d=d3.str();
                tracker->update_camera(iso);''')
s=s.replace('return out.str()+"}";', 'return out.str()+",\\"diagnostic_armors2d\\":"+diag2d+",\\"diagnostic_armors3d\\":"+diag3d+"}";')
(R/'main.cpp').write_text(s);(R/'WRAPPER.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),fromfile='original/main.cpp',tofile='near20/main.cpp')))
(R/'tracking_mode').write_text('single\n')
# Explicit CPU/model-path only local substitution, all numeric config unchanged.
import re
cfg=(W/'near20-single-deployment-review-v1/config__config.yaml').read_text();cfg=cfg.replace('infer_device: "GPU"','infer_device: "CPU"');cfg=cfg.replace('model_location: "shenzhen-0526.onnx"','model_location: "'+str(B/'models/shenzhen-0526.onnx')+'"')
(R/'config.yaml').write_text(cfg)
(R/'executor.yaml').write_bytes((W/'near20-single-deployment-review-v1/camera_vision.yaml').read_bytes())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
(R/'PRE_BUILD.json').write_text(json.dumps({'scope':'One diagnostic wrapper TU, original production-identical PnP/tracker reused, single only; inputs explicitly distinguish ideal corner injection from real detector frames','files':{str(p):sha(p)for p in[R/'main.cpp',R/'config.yaml',R/'executor.yaml',R/'tracking_mode',B/'candidate/src/kernel/tracker.cpp',B/'candidate/src/utility/math/solve_pnp/pnp_solution.cpp']}},indent=2))

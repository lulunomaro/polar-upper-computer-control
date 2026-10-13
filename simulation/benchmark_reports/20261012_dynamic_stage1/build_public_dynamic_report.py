"""Build a small score report only after all six frozen pairs are audited."""
from pathlib import Path
import argparse,hashlib,json,shutil
from summarize_dynamic_stage1 import summarize
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,j):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(j,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def require(x,m):
 if not x:raise ValueError(m)
def build(stage,analysis,out):
 require(not out.exists(),'Do not overwrite published report');results=stage/'formal_results';j=summarize(stage,results);require(j['completed_audited_pairs']==6 and read(results/'COMPLETED.json')['runs']==12,'All12 audited registered runs required');out.mkdir(parents=True)
 write(out/'RESULTS.json',j);shutil.copy2(analysis/'RESOLVED_PARAMETERS.json',out/'RESOLVED_PARAMETERS.json')
 for src,dest in [(results/'PROGRESS.json','TERMINAL_PROGRESS.json'),(results/'EXECUTION_BRIDGE.json','EXECUTION_BRIDGE.json'),(analysis/'OFFLINE_RECHECK.md','OFFLINE_RECHECK.md')]:shutil.copy2(src,out/dest)
 for name in ('restore_dynamic_evidence.py','test_restore_dynamic_evidence.py','test_real_archives.py'):shutil.copy2(analysis/'archive_restore_review'/name,out/name)
 shutil.copy2(analysis/'archive_restore_review/README.md',out/'RESTORE_EVIDENCE.md')
 shutil.copy2(analysis/'final_offline_recheck/END_TO_END_RESULT.json',out/'OFFLINE_RECHECK_RESULT.json')
 for name in ('DYNAMIC_STAGE1_PLAN.json','NATIVE_QUALIFICATION_PLAN.json','AMENDMENT_01_INHERITED_VISUAL_GEOMETRY.json','AMENDMENT_02_DISCRETE_COLLISION_ERROR.json','CONTACT_VELOCITY_ERROR_BOUNDS.json'):shutil.copy2(stage/'registration'/name,out/name)
 snapshot=read(stage/'SOURCE_SNAPSHOT.json');lock=read(stage/'runtime/registration/EXECUTION_LOCK.json');py=snapshot['python_runtime_identity'];module_names=['benchmark/runner.py','benchmark/plant.py','benchmark/fire_transport.py','benchmark/scoring.py','timing_revision/fire_level_delay.py','dynamic_revision/motion.py','dynamic_revision/scene.py','dynamic_revision/plant.py'];identity={'schema':'dynamic-stage1-public-identity-v1','protocol_id':j['protocol_id'],'source_commits':j['sources'],'source_snapshot_sha256':H(stage/'SOURCE_SNAPSHOT.json'),'qualified_execution_lock_sha256':H(stage/'runtime/registration/EXECUTION_LOCK.json'),'native_evidence_manifest_sha256':lock['native_evidence_manifest_sha256'],'native_qualification_plan_sha256':lock['qualification_plan_sha256'],'native_exact_repeat_sha256':lock['exact_repeat_result_sha256'],'source_entry_repository_commit':'42524b971b3f89ab4554c961cf4cf96a066d0ac4','runtime_module_sha256':{p:H(stage/'runtime'/p) for p in module_names},'source_assets':lock['variants'],'python_version':py['python_version'],'python_packages':[{'name':p['name'],'version':p['version']} for p in py['packages']],'scope':'Hashes identify the original local run. Machine-local absolute paths are omitted; another host rebuilds and records its own identity.'};write(out/'IDENTITY.json',identity)
 audits=[]
 for row in j['rows']:
  for role,v in row['variants'].items():
   name=row['pair_id']+'_'+role+'_audit.json';a=read(results/name);audits.append({'case':row['pair_id'],'role':role,'summary_sha256':v['summary_sha256'],'audit_sha256':H(results/name),'record_integrity':a['record_integrity'],'complete_fire_status':a['complete_fire_archive']['status'],'physics_steps_replayed':a['complete_fire_archive']['physics_steps_replayed'],'fire_attempt_rows_verified':a['complete_fire_archive']['attempt_rows_verified'],'independent_uid_status':a['independent_uid']['status'],'raw_file_sha256':dict(a['independent_uid']['file_sha256'],**a['complete_fire_archive']['file_sha256']),'contact_threshold_sensitive_count':a['contact_threshold_sensitivity']['threshold_sensitive_contacts'],'max_conservative_projectile_speed_m_s':a['contact_threshold_sensitivity']['maximum_projectile_conservative_speed_m_s']})
 write(out/'AUDIT_SUMMARY.json',audits)
 archives=[]
 for folder in ['native_qualification']+['pair'+str(i) for i in range(1,7)]:
  for x in read(analysis/'checkpoints'/folder/'LIBRARY_INDEX.json'):archives.append({'file_name':x['file_name'],'sha256':x['sha256']})
 for x in read(stage/'REQUIRED_SOURCE_ARCHIVES.json')['archives']:archives.append(x)
 archives.append({'file_name':'Dynamic_stage1_pre_native_source_protocol_and_CPU_evidence.zip','sha256':'dbbc53459871568938dabceb53d864a0819bf312db7756481858915d4c7c310f'})
 write(out/'EVIDENCE_ARCHIVES.json',{'access':'Archives are separately retained. Filenames and SHA256 identify them; this index grants no public access.','archives':archives})
 for name in ('summarize_dynamic_stage1.py','test_summary_completeness.py','package_dynamic_evidence.py','check_censor_boundary.py','build_public_dynamic_report.py'):shutil.copy2(analysis/name,out/name)
 names=['恒定 +2π','不反转正弦变速','过零反转','相邻板固定高低','整体正弦升降','反转＋高低＋升降']
 lines=['# 六种动态目标的两源对照','','全部 6 对、12 次均按预注册完成并通过逐 UID、原始像素、几何及全火控归档审计。距离均为 3.5 m，seed 131071；每机制只有 1 个配对样本。','','首杀时间从计分起点计算，20 s 内未击毁标删失。发射/装甲接触/有效扣血分别计数，下表只列首生命发射 UID 队列，并保留这些 UID 在死亡后的最终结算。跟踪覆盖以完整 20 s 的 2000 个控制 tick 为分母。','','|机制|40f7 首杀秒|40f7 发射/装甲/有效|079a 首杀秒|079a 发射/装甲/有效|跟踪覆盖 40f7/079a|','|---|---:|---|---:|---|---|']
 for label,row in zip(names,j['rows']):
  vals=[]
  for role in ('baseline_40f7','combined_079a'):
   r=row['variants'][role];k=r['first_kill'];w=r['first_life_launch_cohort'];vals.append((f"{k['time_s']:.6f}" if k['event'] else '未击毁，20s删失',f"{w['launched']}/{w['geometric_armor_contacts']}/{w['valid_damage_hits']}",f"{r['tracking_fraction']*100:.2f}%"))
  lines.append('|'+ '|'.join([label,vals[0][0],vals[0][1],vals[1][0],vals[1][1],vals[0][2]+'/'+vals[1][2]])+'|')
 lines += ['', '## 条件与解释', '', '- 40f7 是固定旧源码；079a 是已接受 muzzle/收敛修复与 guarded tracking 的组合。此阶段没有重新运行南理上游版本，也没有纳入之后的新代码。', '- 六机制的幅频、初相、板高和执行顺序见原始 DYNAMIC_STAGE1_PLAN.json。恒速是 +2π；不反转变速为 2π±π、0.35Hz；反转为 ±3π、0.35Hz；固定板高偏移为 ±25mm；整体升降为 ±30mm、0.4Hz。', '- 使用新的外生解析运动夹具，目标的实际板位姿与速度供物理碰撞和渲染共同使用；目标真值只进入评估日志。不能同旧 v4 力矩伺服场景混合统计。', '- 两源使用相同 reference 火控参数：40ms、120°、preaim=true，muzzle配置0.38m。旧源码在普通分支未完整使用枪口外参，源码行为差异保留。此配置不等于仓库部署0ms/60°/preaim=false配置。', '- 80Hz capture、36Hz detector机会、100Hz控制、2000Hz物理、20Hz供弹、22.5m/s；时间窗为[2,22)，保留结算到25.01s。普通true/false均延迟40ms；安全状态立即清队；实际发弹读取当时枪口。', '- 所有结果、删失及失败保留。一个seed不能估计变异范围、统计显著性或总体最优。较高跟踪率不保证较快首杀。', '- 图像域仍未通过真实相机/CAD/贴纸资格；未做新距离、其他幅频、组合DR或真机实时性能验证。继承的非碰撞后盖视觉重叠、真空plant与source阻力模型差异保留。', '- 有限步长碰撞的12m/s近阈值事件单独标记，不调整评分。见 AUDIT_SUMMARY.json 和两份原始范围附录。', '', '## 复现与证据', '', '入口源码及静态注册见仓库 commit 42524b971b3f89ab4554c961cf4cf96a066d0ac4 的 simulation/dynamic_armor_stage1。该增量依赖外部完整基础源码、模型、运行依赖和资格材料；克隆这份报告本身不能运行完整闭环。EVIDENCE_ARCHIVES.json 仅提供保存档案的文件名和 SHA256。', '', '同机已实际运行四次6.01s native资格，两源各重复两次，8类功能事件完全一致。尚未实际执行跨硬件复现；新机器需要重新构建、登记运行身份并资格验证，不能把本机绝对路径或已编译产物哈希直接当作新机证明。', '', '已知冻结入口边界：若首次死亡仅发生在计分窗后的结算期，评分会正确删失，但旧入口的死亡耗时比较会保守停止；不得通过改分或换seed规避，应另版本修校验器。', '', '机器聚合与审计摘要保留完整精度；公开档案索引不含私有存储标识、下载地址或机器路径。', '', '原始 ZIP 离线恢复、重算全部结果和重新构建的分层说明见 OFFLINE_RECHECK.md；恢复器的校验边界见 RESTORE_EVIDENCE.md。']
 (out/'README.md').write_text('\n'.join(lines)+'\n')
 manifest={str(p.relative_to(out)):H(p) for p in sorted(out.rglob('*')) if p.is_file()};write(out/'MANIFEST_SHA256.json',manifest)
 return {'payload_files':len(manifest),'manifest_sha256':H(out/'MANIFEST_SHA256.json')}
def main():
 p=argparse.ArgumentParser();p.add_argument('--stage',type=Path,required=True);p.add_argument('--analysis',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();print(json.dumps(build(a.stage.resolve(),a.analysis.resolve(),a.out.resolve())))
if __name__=='__main__':main()

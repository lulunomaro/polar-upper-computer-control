# v50 = the current best recipe (ring_track + far bucket + warm trigger) **plus `--static_frac 0.25`**,
# on the same two seeds as v46, so the static row is a paired comparison.
#
# Why: every arm in this workstream loses to its own Δ≡0 reference on a *stationary* target -- the best
# candidate reads 9.70 against 10.45 hits per episode -- while beating it from 5 rad/s up.  A gate that
# drops the correction while the target is not rotating recovers that in the twin (+0.74) but not in
# MuJoCo, where the correction already helps at static; the durable fix is for the policy itself not to
# waste aim quality there.  `--static_frac` keeps a quarter of the environments in the 0-1 rad/s band at
# every curriculum stage (the flag v37 introduced and v39's combination failed with -- but the recipe has
# changed twice since: warm trigger and the far bucket are both new).
#
# Success criterion (paired, seed-for-seed): the static row moves from ~9.7 toward the Δ≡0 reference
# 10.45 without costing the 5-20 rad/s rows.
#
# Safety: starts immediately (the v49 queue is finished).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v50] starting static-band arm $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v50_static_s$sd.json"
    $ckpt = "checkpoints\best_actor_v50_static_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v50_static_s$sd.out.log"
    Write-Output "[v50] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --static_frac 0.25 `
        --stage_cap 60 --stage_threshold_scale 0.65 --abort_on_collapse `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v50] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

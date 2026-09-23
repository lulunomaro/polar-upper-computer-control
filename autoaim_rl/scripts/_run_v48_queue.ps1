# v48 = the translation specialist (v36: `ring` base + motion curriculum) with the warm trigger.
#
# Why: goal §22's remaining outliers are the two translation rows, and v36 is the only arm that moved
# them (10.08/10.19 hits per episode under random-acceleration translation against the delivered
# artefact's 8.24).  v36 predates the warm-trigger finding, and its seeds were not re-checked after it;
# since the warm trigger bounded the spin recipe's downside at no cost to the median
# (`V47_WARM_RECIPE_20260924.md`), the translation arm should get the same treatment before it is
# offered as half of a two-policy deployment (spin specialist + translation specialist).
#
# The base must stay `ring`: v43 showed that the same motion curriculum on the `ring_track` base buys
# nothing and costs 3.4 hits of spin (`V43_MOTION_TRACK_20260924.md`).
#
# Safety: starts immediately (the v47 queue is finished).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v48] starting warm translation arm $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v48_motion_warm_s$sd.json"
    $ckpt = "checkpoints\best_actor_v48_motion_warm_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v48_motion_warm_s$sd.out.log"
    Write-Output "[v48] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --motion_curriculum --init_fire_logit 1.5 --stage_cap 60 --stage_threshold_scale 0.65 `
        --abort_on_collapse --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v48] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

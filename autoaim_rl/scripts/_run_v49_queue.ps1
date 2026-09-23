# v49 = two more seeds of the *cold* translation specialist (v36 recipe: `ring` base, motion
# curriculum, no warm trigger), seeds 3 and 5.
#
# Why: the two-policy plan pairs the warm spin candidate with a translation arm, and that arm currently
# rests on two seeds (v36: 10.08 hits/episode under random-acceleration translation for s7; s11 healthy
# on spin but never scored on translation).  v48 showed the *warm* variant of this recipe is worse
# (6.98) and collapse-prone (one seed caught by the guard), so the cold recipe is the one that needs a
# seed distribution before it can be offered as half of a deployment.
#
# Safety: starts immediately (the v48 queue is finished).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(3, 5),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v49] starting cold translation seed sweep $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v49_motion_s$sd.json"
    $ckpt = "checkpoints\best_actor_v49_motion_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v49_motion_s$sd.out.log"
    Write-Output "[v49] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --motion_curriculum --stage_cap 60 --stage_threshold_scale 0.65 `
        --abort_on_collapse --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v49] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

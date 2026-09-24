# v54 = two more seeds of the *delivered* recipe (ring_track + far bucket + warm trigger), to
# (a) confirm the recipe's stability beyond the four seeds measured so far
#     (28.29 / 27.74 / 25.18 / 23.16 hits per episode) and (b) see whether the median can be lifted
#     without picking a lucky seed.
#
# Delivered as of 2026-09-24: `checkpoints/best_actor.pt` = `best_actor_v47_warmfire_s5.pt`
# (docs/DELIVERY_NOTE_20260924.md).  Every new seed is screened in MuJoCo before it is considered --
# three of the six best twin arms turned out to be unusable in the second engine
# (evaluation/reports/MUJOCO_SCREEN_20260924.md).
#
# Safety: starts immediately (the queue is empty).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(13, 17),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v54] starting delivered-recipe seed sweep $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v54_delivered_s$sd.json"
    $ckpt = "checkpoints\best_actor_v54_delivered_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v54_delivered_s$sd.out.log"
    Write-Output "[v54] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --stage_cap 60 --stage_threshold_scale 0.65 `
        --abort_on_collapse --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v54] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

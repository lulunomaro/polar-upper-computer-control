# v52 = the current best recipe plus a **much** larger regime-specific correction price
# (`--static_correction_penalty 10.0`), because w=1.0 was measured to be inert.
#
# Diagnostic that motivates it (scripts ran inline, numbers in STATIC_GATE_20260924.md): the head's
# correction is regime-*blind* -- mean |delta| is 0.159 at 0 rad/s and 0.158 at 10 rad/s for the
# candidate, and 0.156 / 0.157 for v51 (price 1.0).  A price of 1.0 accumulates to only ~4 % of the
# episode's hit reward, so the policy never feels it.  At w=10 the price is ~40 % of the hit reward on
# static environments only, which is the smallest setting that can plausibly make the recurrent net
# learn to tell "this target is not moving" from its own history (the observation has no explicit omega).
#
# Success criterion (paired, seed-for-seed against v46/v51): static row moves from ~8-9.7 toward the
# Δ≡0 reference 10.45 while the 5-20 rad/s rows hold at their v46/v51 values.
#
# Safety: starts only after the v51 queue printed "[v51] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [double]$Penalty = 10.0,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v51_queue.out.log' `
                                  -Pattern '\[v51\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v52] v51 did not finish cleanly within $MaxWaitMin min; not starting v52"
    exit 0
}
Write-Output "[v52] v51 finished; starting strong static-price run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v52_staticprice10_s$sd.json"
    $ckpt = "checkpoints\best_actor_v52_staticprice10_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v52_staticprice10_s$sd.out.log"
    Write-Output "[v52] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --static_correction_penalty $Penalty `
        --stage_cap 60 --stage_threshold_scale 0.65 --abort_on_collapse `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v52] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

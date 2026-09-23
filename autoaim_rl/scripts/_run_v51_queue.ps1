# v51 = the current best recipe (ring_track + far bucket + warm trigger) plus a **regime-specific
# correction price**: `--static_correction_penalty 1.0` charges |correction|^2 only while the target is
# not spinning.
#
# Why this instead of more slow-band environments: the head's correction is measured to cost 0.75-2.2
# hits per episode at static and to earn its keep above ~2 rad/s
# (`evaluation/reports/STATIC_GATE_20260924.md`), and the two training-side levers tried for it
# (--static_frac, v39 and v50) both made the *whole* policy worse (v50: 16.0 hits/episode against the
# candidate's 28.3).  Pricing the pathology directly keeps the correction free where it pays.
#
# Calibration: the raw per-step price is w*|delta|^2; with the correction the arm actually uses
# (~0.2 m) and 100-200 step episodes, w=1.0 accumulates to roughly one hit reward, i.e. it pays the
# policy to drop a useless correction but not to stop correcting when it matters.
#
# Safety: starts only after the v50 queue printed "[v50] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [double]$Penalty = 1.0,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v50_queue.out.log' `
                                  -Pattern '\[v50\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v51] v50 did not finish cleanly within $MaxWaitMin min; not starting v51"
    exit 0
}
Write-Output "[v51] v50 finished; starting static-correction-price run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v51_staticprice_s$sd.json"
    $ckpt = "checkpoints\best_actor_v51_staticprice_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v51_staticprice_s$sd.out.log"
    Write-Output "[v51] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --static_correction_penalty $Penalty `
        --stage_cap 60 --stage_threshold_scale 0.65 --abort_on_collapse `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v51] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

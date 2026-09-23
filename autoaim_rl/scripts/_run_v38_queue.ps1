# v38 = v30 recipe (ring base + small std + correction smoothness) but the actor now corrects
# `ring_track`: a coasting, omega-smoothed ring tracker that matches baseline B's own estimator.
#
# Measured: the delivered 2-frame ring base gives the delta=0 + always-fire reference 24.53
# hits/episode over the five scenarios; `ring_track` gives 26.99 (+10%), i.e. B's tracker quality
# (B itself is ~27.05).  This is the last identified "real" headroom: the per-shot hit rate of the
# reference rises from 0.480 to ~0.54, which is exactly the gap to B.
#
# Safety: starts only after the v31 queue printed "[v31] seed=11 exit=0" -- re-ordered to the front of
# the queue because it is the arm that directly targets goal 19 (base quality + neutral head).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v31_queue.out.log' `
                                  -Pattern '\[v31\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v38] v37 did not finish cleanly within $MaxWaitMin min; not starting v38"
    exit 0
}
Write-Output "[v38] v37 finished; starting ring_track run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v38_track_s$sd.json"
    $ckpt = "checkpoints\best_actor_v38_track_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v38_track_s$sd.out.log"
    Write-Output "[v38] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v38] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

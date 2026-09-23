# v25 = v23 recipe (zero-init head, std 0.05, fire prior) + the ring-model base lead (baseline B's
# own centre+rotation estimator) as the analytic base the actor corrects.
#
# v10 tried the ring base and failed, but it ran with the broken action parameterisation (random init,
# std 0.3) that we now know destroys the head -- so that negative result does not transfer.  The ring
# base is the one classical component the RL has never had a fair shot at: baseline B is ahead of the
# policy precisely at 10-20 rad/s (0.432/0.441/0.441 vs 0.383/0.266/0.256), which is where its
# rotation model matters.
#
# Safety: starts only after the v23 queue printed "[v23] seed=11 exit=0" (this arm runs before v24).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 90
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v23_queue.out.log' `
                                  -Pattern '\[v23\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v25] v24 did not finish cleanly within $MaxWaitMin min; not starting v25"
    exit 0
}
Write-Output "[v25] v24 finished; starting ring-base re-test $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v25_ring_s$sd.json"
    $ckpt = "checkpoints\best_actor_v25_ring_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v25_ring_s$sd.out.log"
    Write-Output "[v25] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --init_fire_logit 1.5 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v25] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

# v10 = v9 recipe (v2 action/curriculum + threshold x0.65, cap 60) with the actor correcting
# baseline B's ring lead instead of a constant-velocity lead.  Rationale (measured 2026-09-23):
# the RL actor asks for ~0.21 m corrections where the ring model needs 0.034 m, and it loses to
# that model at 10-20 rad/s; giving the actor the strongest classical base turns the learned term
# into a small residual and makes "RL beats the baseline on its own base" a fair question.
#
# Safety: this only starts after the v9 loop has *cleanly* finished (its driver writes
# "[v9] seed=11 exit=0").  A manual kill leaves no such marker, so nothing is auto-restarted.
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 45
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v9_loop.out.log' `
                                  -Pattern '\[v9\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v10] v9 did not finish cleanly within $MaxWaitMin min; not starting v10"
    exit 0
}
Write-Output "[v10] v9 finished; starting ring-base run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v10_ring_s$sd.json"
    $ckpt = "checkpoints\best_actor_v10_ring_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v10_ring_s$sd.out.log"
    Write-Output "[v10] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead ring --stage_cap 60 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v10] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

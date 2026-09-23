# v24 = v21 (zero-init head + small std) + deliberate distance coverage: 20% of envs in the
# point-blank bucket (0.4-1.2 m) and 20% beyond the main range (7.7-12 m).
#
# Why: the OOD gate (goal 23) currently reports point_blank_0p4m -80% and far_8_12m -65%.  The main
# range is log-uniform over 0.4-7.7 m, so only ~7.5% of envs ever see <0.5 m, and 8-12 m is outside
# training entirely.  The goal explicitly allows extending the training range later (stage 9), and
# graceful degradation is a stated acceptance criterion, so the coverage is the fix rather than a
# tolerance change.
#
# Safety: starts only after the v25 queue printed "[v25] seed=11 exit=0" (re-ordered so the ring-base
# arm, which attacks the main objective, runs before this OOD-coverage arm).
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v25_queue.out.log' `
                                  -Pattern '\[v25\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v24] v23 did not finish cleanly within $MaxWaitMin min; not starting v24"
    exit 0
}
Write-Output "[v24] v23 finished; starting distance-coverage run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v24_dist_s$sd.json"
    $ckpt = "checkpoints\best_actor_v24_dist_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v24_dist_s$sd.out.log"
    Write-Output "[v24] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 --init_fire_logit 1.5 `
        --near_frac 0.2 --far_frac 0.2 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v24] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

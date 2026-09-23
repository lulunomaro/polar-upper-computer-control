# v30 = v26 recipe (ring base, small std, correction cost) + a real smoothness price:
# --jerk_penalty 1.0 instead of the environment's negligible -0.02.
#
# Measured why (v26_s7, ring base, 128 envs x 200 steps):
#   policy  : static gate-open 0.201, 12.36 shots, 9.76 hits
#   delta=0 : static gate-open 0.243, 13.67 shots, 11.77 hits   (identical trigger)
# The head's correction is only 2.5 cm, but it *jitters*, and the environment's gate is bore-vs-command:
# a moving command is harder to satisfy, so windows are lost.  Smoothing the correction keeps the
# useful slow component (latency/lead bias) and stops paying gate windows for it.
#
# Safety: starts only after the v24 queue printed "[v24] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v24_queue.out.log' `
                                  -Pattern '\[v24\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v30] v24 did not finish cleanly within $MaxWaitMin min; not starting v30"
    exit 0
}
Write-Output "[v30] v24 finished; starting smooth-correction run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v30_smooth_s$sd.json"
    $ckpt = "checkpoints\best_actor_v30_smooth_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v30_smooth_s$sd.out.log"
    Write-Output "[v30] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --correction_penalty 0.05 `
        --jerk_penalty 1.0 --stage_cap 60 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v30] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

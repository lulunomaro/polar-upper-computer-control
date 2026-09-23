# v40 = v25 recipe (ring base, zero-init head, small std) + goal 9's last missing motion mode:
# --target_motion constant_accel (start at rest, accelerate sideways at 0.5-3 m/s^2, speed capped at
# 5 m/s).  Every other mode the goal lists is already wired (cv / s_curve / stop_and_go /
# random_accel / spin accel-decel / reversal / 2-plate).
#
# Safety: starts only after the v36 queue printed "[v36] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v36_queue.out.log' `
                                  -Pattern '\[v36\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v40] v36 did not finish cleanly within $MaxWaitMin min; not starting v40"
    exit 0
}
Write-Output "[v40] v36 finished; starting constant-acceleration run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v40_caccel_s$sd.json"
    $ckpt = "checkpoints\best_actor_v40_caccel_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v40_caccel_s$sd.out.log"
    Write-Output "[v40] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --target_motion constant_accel `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v40] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

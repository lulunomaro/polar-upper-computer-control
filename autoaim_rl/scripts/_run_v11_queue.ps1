# v11 = v9 recipe (CV base, random init, threshold x0.65, cap 60) + dense aim-quality shaping
# (goal 14 `impact_point_distance_reward`, weight 0.05 before reward_scale).  Rationale, measured:
# in both engines "do nothing" (delta=0) beats the learned head (twin mean 0.497 vs 0.344; MuJoCo
# 0.385 vs 0.121) and the head asks for ~0.2 m corrections on a stationary target, so the reward
# gives it no per-step signal about whether the commanded aim is good.  One variable changed vs v9.
#
# Safety: only starts after the v10 queue printed "[v10] seed=11 exit=0"; a manual kill leaves no
# marker, so nothing is auto-restarted.
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 60
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v10_queue.out.log' `
                                  -Pattern '\[v10\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v11] v10 did not finish cleanly within $MaxWaitMin min; not starting v11"
    exit 0
}
Write-Output "[v11] v10 finished; starting aim-shaping run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v11_aimsh_s$sd.json"
    $ckpt = "checkpoints\best_actor_v11_aimsh_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v11_aimsh_s$sd.out.log"
    Write-Output "[v11] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --aim_shaping_weight 0.05 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v11] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

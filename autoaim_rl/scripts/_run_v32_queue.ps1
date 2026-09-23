# v32 = v25 recipe (ring base) + the joint-limit penalty charged per *crossing* instead of per step,
# plus 20% of envs spawned at point-blank range.
#
# Measured defect this fixes (2026-09-23, v26_s7, ring base, 128 envs x 100 steps):
#   point_blank (0.4-0.5 m): hit 0.102, 0.1 shots, reward_joint_limit -38.3, episode reward -38.7
#   normal     (2.0-4.0 m): hit 0.757, 14.2 shots, reward_joint_limit  0.0, episode reward +5.7
# Aiming at a 0.4 m target puts the ballistic reference outside the pitch limit, and the per-step
# penalty charges ~76 steps x -0.5 = -38 per episode -- 8x the hit reward.  The policy learns that the
# near regime is a trap, which is exactly the axis the OOD gate reports at -77%.  Goal 14's penalty is
# meant to stop the policy driving the gimbal into its limits, not to punish an unreachable target.
#
# Safety: starts only after the v38 queue printed "[v38] seed=11 exit=0" (v38 was moved to the front).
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v38_queue.out.log' `
                                  -Pattern '\[v38\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v32] v31 did not finish cleanly within $MaxWaitMin min; not starting v32"
    exit 0
}
Write-Output "[v32] v31 finished; starting limit-event + near-coverage run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v32_limitevt_s$sd.json"
    $ckpt = "checkpoints\best_actor_v32_limitevt_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v32_limitevt_s$sd.out.log"
    Write-Output "[v32] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 `
        --joint_limit_mode event --near_frac 0.2 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v32] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

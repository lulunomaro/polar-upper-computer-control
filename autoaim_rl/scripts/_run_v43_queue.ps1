# v43 = the delivered v38 recipe (ring_track base, zero-init head, std 0.05/0.10, jerk 1.0) **plus the
# motion curriculum**, because translation is now the largest remaining goal-22 gap.
#
# The post-contract-fix table (`FINAL_VERDICT.md` §4) leaves only two rows outside +-0.07: Translation
# (twin 0.142 / MuJoCo 0.316) and Spin+move (0.152 / 0.340) -- and in both the *twin* is the pessimistic
# side.  v36 (motion curriculum, base `ring`) scored 10.08/10.19 hits per episode under
# random-acceleration translation against the delivered artefact's 8.24, so the axis responds to
# training; this arm asks the same question with the delivered recipe's base and smoothing.
#
# Safety: starts only after the v42 queue printed "[v42] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v42_queue.out.log' `
                                  -Pattern '\[v42\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v43] v42 did not finish cleanly within $MaxWaitMin min; not starting v43"
    exit 0
}
Write-Output "[v43] v42 finished; starting motion+ring_track run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v43_motion_track_s$sd.json"
    $ckpt = "checkpoints\best_actor_v43_motion_track_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v43_motion_track_s$sd.out.log"
    Write-Output "[v43] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --motion_curriculum --stage_cap 60 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v43] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

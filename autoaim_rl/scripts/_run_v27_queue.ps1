# v27 = v21 recipe + a higher spin ceiling: the curriculum's top stage is capped at 25 rad/s instead
# of 20 (goal 16 stage 9 explicitly allows extending the range; goal 23 tests 22/25/30 rad/s against a
# 20 rad/s training ceiling and the gate currently reports -61% / -44% on the first two).
#
# The flag (--spin_max) only rewrites the ladder's spin values, so distance buckets, the action
# parameterisation and the reward stay identical to v21 -- one variable.
#
# Safety: starts only after the v26 queue printed "[v26] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v26_queue.out.log' `
                                  -Pattern '\[v26\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v27] v26 did not finish cleanly within $MaxWaitMin min; not starting v27"
    exit 0
}
Write-Output "[v27] v26 finished; starting extended-spin run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v27_spin25_s$sd.json"
    $ckpt = "checkpoints\best_actor_v27_spin25_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v27_spin25_s$sd.out.log"
    Write-Output "[v27] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --spin_max 25 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v27] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

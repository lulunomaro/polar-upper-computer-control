# v37 = v25 recipe + a *slow-band floor* (--static_frac 0.25) + lighter distance buckets
# (0.15 near / 0.15 far).
#
# Why: v24 (0.2/0.2 distance buckets) is the first arm whose damage beats its own base (25.99 vs 25.31)
# and whose MuJoCo transfer beats delta=0 everywhere, but its stationary hit rate fell to 0.457-0.559
# against a 0.613-0.699 base.  The cause is curriculum forgetting: the stage sets spin in (0, spin_max),
# so by the last stage only ~5% of envs are below 1 rad/s.  This arm keeps a quarter of the envs slow at
# every stage while retaining most of the distance coverage.
#
# Safety: starts only after the v38 queue printed "[v38] seed=11 exit=0" -- moved to the front after
# v38 showed the only remaining loss is the stationary case.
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
    Write-Output "[v37] v36 did not finish cleanly within $MaxWaitMin min; not starting v37"
    exit 0
}
Write-Output "[v37] v36 finished; starting slow-band + distance run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v37_slowband_s$sd.json"
    $ckpt = "checkpoints\best_actor_v37_slowband_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v37_slowband_s$sd.out.log"
    Write-Output "[v37] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 `
        --static_frac 0.25 --near_frac 0.15 --far_frac 0.15 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v37] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

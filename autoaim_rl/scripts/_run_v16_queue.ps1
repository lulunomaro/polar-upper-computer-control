# v16 = the v9 recipe with 4x the budget (2000 iterations, ~55 min/seed, 2 seeds).
#
# Why: every recipe lever tried so far moves a *single* seed by less than the seed-to-seed spread
# (v9 static 0.534 vs 0.280; v11 static 0.561 vs 0.186 for the same recipe).  The per-seed budget is
# 500 iterations x 24 steps x 256 envs ~= 3M samples, i.e. the runs are plausibly still in a noisy
# plateau rather than converged.  This arm isolates "more optimisation" from every other lever.
#
# Safety: starts only after the v15 queue printed "[v15] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 2000,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 120
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v15_queue.out.log' `
                                  -Pattern '\[v15\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v16] v15 did not finish cleanly within $MaxWaitMin min; not starting v16"
    exit 0
}
Write-Output "[v16] v15 finished; starting long-budget run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v16_long_s$sd.json"
    $ckpt = "checkpoints\best_actor_v16_long_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v16_long_s$sd.out.log"
    Write-Output "[v16] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --stage_cap 200 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v16] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

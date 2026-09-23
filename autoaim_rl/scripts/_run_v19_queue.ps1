# v19 = v17 (small aim std) + 4x budget (2000 iterations, ~55 min/seed, 2 seeds).
# v16 was cancelled before it ran so the budget arm is tested with the corrected exploration std
# rather than on top of the defect it was meant to isolate.
# Safety: starts only after the v18 queue printed "[v18] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v18_queue.out.log' `
                                  -Pattern '\[v18\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v19] v18 did not finish cleanly within $MaxWaitMin min; not starting v19"
    exit 0
}
Write-Output "[v19] v18 finished; starting long-budget run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v19_long_s$sd.json"
    $ckpt = "checkpoints\best_actor_v19_long_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v19_long_s$sd.out.log"
    Write-Output "[v19] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 `
        --stage_cap 200 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v19] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

# v31 = v25 recipe (ring base, zero-init head, small std) + an EMA of the parameters (decay 0.99,
# i.e. roughly the last 100 iterations) saved as the checkpoint.
#
# Why this and not another reward knob: today's runs move by more between seeds than between levers.
# v25 gave 26.19 (s11) and 22.70 (s7) hits/episode for the *same* recipe; v26 gave 24.08 (s7) and
# 22.70 (s11).  A single end-of-run weight sample is a noisy estimator, and the fix that costs no
# extra GPU time is to average the trajectory of the last ~100 iterations.
#
# Safety: starts only after the v30 queue printed "[v30] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 150
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v30_queue.out.log' `
                                  -Pattern '\[v30\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v31] v30 did not finish cleanly within $MaxWaitMin min; not starting v31"
    exit 0
}
Write-Output "[v31] v30 finished; starting EMA run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v31_ema_s$sd.json"
    $ckpt = "checkpoints\best_actor_v31_ema_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v31_ema_s$sd.out.log"
    Write-Output "[v31] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --ema_decay 0.99 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v31] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

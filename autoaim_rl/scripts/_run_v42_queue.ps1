# v42 = the dropout band (goal 12/13 "dropout 0-10 %, burst 1-5 frames") for the first time.
#
# Why this arm exists: the twin used a *fixed* 2 % PnP dropout rate scaled by dr_scale, so no policy
# ever met the 5-10 % band that `configs/domain_randomization.yaml` configures and that the goal's
# acceptance table tests.  Measured 2026-09-23 in MuJoCo at 10 % frame loss with the same ONNX and the
# same gate: the learned trigger is unharmed (hit rate 0.409 with the correction forced to zero) but
# the learned correction costs -0.32 (0.091 with it).  The correction had simply never been trained
# in that regime.  --dropout_p_max 0.10 draws a per-environment rate from [0.02, 0.10] at every reset,
# so one run covers the whole configured band.  Recipe otherwise = the delivered v38 (ring_track base,
# zero-init head, std 0.05/0.10, jerk penalty 1.0).
#
# Safety: starts only after the v40 queue printed "[v40] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v40_queue.out.log' `
                                  -Pattern '\[v40\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v42] v40 did not finish cleanly within $MaxWaitMin min; not starting v42"
    exit 0
}
Write-Output "[v42] v40 finished; starting dropout-band run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v42_dropband_s$sd.json"
    $ckpt = "checkpoints\best_actor_v42_dropband_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v42_dropband_s$sd.out.log"
    Write-Output "[v42] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --dropout_p_max 0.10 --stage_cap 60 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v42] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

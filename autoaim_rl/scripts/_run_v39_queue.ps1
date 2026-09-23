# v39 = v37 recipe (slow-band floor + light distance buckets) combined with v38's ring_track base
# and smooth correction head.  This is the combination of the two fixes the measurements point at:
#   * v38 (ring_track + jerk 1.0) = 26.67 hits/episode, beats B at 5/10 rad/s, but static is 0.591 vs
#     a 0.762 base and B's 0.853 -- the whole remaining gap;
#   * v37 (static_frac 0.25) keeps a quarter of the envs in the 0-1 rad/s band so the curriculum
#     cannot forget the stationary case.
#
# Safety: starts only after the v37 queue printed "[v37] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v37_queue.out.log' `
                                  -Pattern '\[v37\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v39] v37 did not finish cleanly within $MaxWaitMin min; not starting v39"
    exit 0
}
Write-Output "[v39] v37 finished; starting slow-band + ring_track run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v39_combo_s$sd.json"
    $ckpt = "checkpoints\best_actor_v39_combo_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v39_combo_s$sd.out.log"
    Write-Output "[v39] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --static_frac 0.25 --near_frac 0.15 --far_frac 0.15 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v39] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

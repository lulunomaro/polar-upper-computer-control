# v17 = v9 recipe + a *sane* exploration std for the aim dims (init 0.05 m, clamped at 0.10 m).
#
# Root cause this tests (measured 2026-09-23): the default exploration std is 0.3 m, i.e. 4x the
# plate half-width (0.0675 m).  Every rollout therefore samples corrections three times larger than
# the target, the advantage signal for the aim head is mostly noise, and the head settles on a
# ~0.2-0.3 m offset.  v12 (cap 0.15 m with std 0.3 m) collapsed to ~0 hits, which is the same defect
# from the other side: a cap below the std biases every update.
#
# Safety: starts only after the v12 queue printed "[v12] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v12_queue.out.log' `
                                  -Pattern '\[v12\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v17] v12 did not finish cleanly within $MaxWaitMin min; not starting v17"
    exit 0
}
Write-Output "[v17] v12 finished; starting small-std run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v17_std_s$sd.json"
    $ckpt = "checkpoints\best_actor_v17_std_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v17_std_s$sd.out.log"
    Write-Output "[v17] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v17] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

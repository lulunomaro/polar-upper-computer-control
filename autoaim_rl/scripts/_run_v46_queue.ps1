# v46 = the v44/v45 recipe (ring_track + jerk + --far_frac 0.25) **plus a warm-open trigger**
# (--init_fire_logit 1.5), on the same two seeds v44 used, so the comparison is paired.
#
# Why: the strict evals of the last several recipes are bimodal, and the pre-training sweep in every
# run JSON records whether the freshly initialised policy fires at all.  Across the 54 runs on disk
# (36 of them with a strict eval):
#
#   fires at init (before > 0.05):  n=26, mean 23.25 hits/ep, median 24.68, max 28.40
#   closed at init (before == 0):   n=32, mean 18.27 hits/ep, median 22.72, max 27.11
#
# A closed trigger at initialisation is a ~5-hit risk factor (not a fate -- v38_track_s11 starts closed
# and still scores 27.11).  `--init_fire_logit` exists and v24 used 1.5; this arm asks whether opening
# the trigger from the first step removes the weak tail, paired against v44's seeds 7 and 11
# (28.40 / 8.41).
#
# Safety: starts only after the v45 queue printed "[v45] seed=5 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v45_queue.out.log' `
                                  -Pattern '\[v45\] seed=5 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v46] v45 did not finish cleanly within $MaxWaitMin min; not starting v46"
    exit 0
}
Write-Output "[v46] v45 finished; starting warm-trigger run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v46_warmfire_s$sd.json"
    $ckpt = "checkpoints\best_actor_v46_warmfire_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v46_warmfire_s$sd.out.log"
    Write-Output "[v46] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --stage_cap 60 --stage_threshold_scale 0.65 `
        --abort_on_collapse --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v46] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

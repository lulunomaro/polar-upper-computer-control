# v47 = two more seeds of the v46 recipe (far bucket + warm trigger), seeds 3 and 5.
#
# v46 showed the paired effect on seeds 7/11: the cold v44 pair was 28.40 / 8.41 (one dead), the warm
# v46 pair 27.74 / 25.18 (none dead).  Two seeds is a paired observation, not a distribution, and the
# delivery recommendation ("swap to v46_s7") should rest on more than one pair -- so this adds the two
# seeds that were cold-tested as v45 (23.86 with a -57.2 % far drop, and 25.41 with -32.5 %).
#
# Safety: starts only after the v46 queue printed "[v46] seed=11 exit=0" (already true).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(3, 5),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v47] starting warm-trigger seed sweep $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v47_warmfire_s$sd.json"
    $ckpt = "checkpoints\best_actor_v47_warmfire_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v47_warmfire_s$sd.out.log"
    Write-Output "[v47] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 --stage_cap 60 --stage_threshold_scale 0.65 `
        --abort_on_collapse --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v47] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

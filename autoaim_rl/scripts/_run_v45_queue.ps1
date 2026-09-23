# v45 = two more seeds of the v44 recipe (delivered recipe + --far_frac 0.25), because v44's seed pair
# came out bimodal: s7 scored 28.40 hits/episode on the incumbent's own distribution and closed the far
# OOD axis (9/9), while s11 collapsed to 8.41.  The workstream has seen the same split before
# (v43_s11 = 2.32, v38_s11 = the zero-shot MuJoCo fire failure), so the delivery candidate needs more
# than one surviving seed before it can replace the incumbent.
#
# Seeds 3 and 5 instead of 7/11 -- 7 and 11 are the two this workstream has used all day, and 11 has
# now collapsed three times.
#
# Safety: starts immediately (the v44 queue is finished).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(3, 5),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v45] starting far-bucket seed sweep $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v45_far_s$sd.json"
    $ckpt = "checkpoints\best_actor_v45_far_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v45_far_s$sd.out.log"
    Write-Output "[v45] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --stage_cap 60 --stage_threshold_scale 0.65 --abort_on_collapse `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v45] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

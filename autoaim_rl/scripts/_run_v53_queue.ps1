# v53 = the **strict, threshold-only** curriculum run that goal §16 asks for.
#
# §16: "每阶段达到指定 success threshold 后再进入下一阶段。不要只使用固定训练步数作为升级标准."
# Every run so far used the safety valve (`--stage_cap 60`), and the log has been recording the reason
# since 2026-09-23 ("by gate" vs "by valve").  No run has ever been threshold-only, so the conformance
# claim for §16 rests on the rule being implemented, not on a run that honoured it end to end.
#
# `--stage_cap 0` disables the valve; the ladder then advances only when the deterministic gate clears
# the stage threshold.  The scale is 0.55 because the published ladder (0.90 ... 0.55) is aspirational:
# measured per-stage hit rates are ~0.6-0.7 on the static stages and ~0.40-0.45 from 5 rad/s up, so a
# 0.55 scale (0.495 ... 0.30) is the strictest ladder this recipe can actually climb on merit.  If it
# stalls, *where* it stalls is the measurement -- that is the point of the run.
#
# Safety: starts immediately (the queue is empty).
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [double]$ThresholdScale = 0.55,
    [int]$MaxWaitMin = 720
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v53] starting threshold-only curriculum run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v53_strict_s$sd.json"
    $ckpt = "checkpoints\best_actor_v53_strict_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v53_strict_s$sd.out.log"
    Write-Output "[v53] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 `
        --far_frac 0.25 --init_fire_logit 1.5 `
        --stage_cap 0 --stage_threshold_scale $ThresholdScale --abort_on_collapse `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v53] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

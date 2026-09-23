# v28 = v26 recipe (ring base, small std, correction cost) + a frozen trigger for the first 250
# iterations (logit pinned at +1.5), then released.
#
# Why: the measured remaining loss at high spin is the trigger.  With the ring base the gate would
# allow 9.1-9.6 shots per episode (baseline B fires them and takes 4.5-4.7 hits) while the trained
# trigger fires 6.8-7.3 and takes 3.2-3.4.  Each skipped gated shot costs about 0.45*10 - 0.55*3 =
# +2.9 raw reward, so holding fire is a learning failure, not a design choice.  Freezing the logit
# while the value function and the aim are learnt under "fire whenever allowed" gives the head a
# starting point where firing is demonstrably profitable; it is then released for the last 250
# iterations.
#
# Safety: starts only after the v27 queue printed "[v27] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 90
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v27_queue.out.log' `
                                  -Pattern '\[v27\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v28] v27 did not finish cleanly within $MaxWaitMin min; not starting v28"
    exit 0
}
Write-Output "[v28] v27 finished; starting frozen-trigger run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v28_frzfire_s$sd.json"
    $ckpt = "checkpoints\best_actor_v28_frzfire_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v28_frzfire_s$sd.out.log"
    Write-Output "[v28] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --correction_penalty 0.05 `
        --init_fire_logit 1.5 --fire_freeze_iters 250 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v28] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

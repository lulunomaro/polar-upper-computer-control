# v23 = v21 (zero-init head + small std) + a trigger prior: the fire head starts at logit +1.5, i.e.
# "fire whenever the environment's gate allows".
#
# Why (measured on v21, 3 eval seeds): at 15-20 rad/s the trained policy fires 1.1-1.7 shots per episode
# and takes 0.4-0.8 hits, while the *same aim* with an always-fire trigger takes 9.1-9.4 shots and
# 4.3-4.7 hits at 43-46% hit rate.  The aim is no longer the problem at high spin -- the timid trigger
# is.  Since the environment already gates every shot (fresh frame + bore within 3 deg + cooldown),
# the prior is safe: the head can still learn to hold fire, it just has to argue for it.
#
# Safety: starts only after the v22 queue printed "[v22] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v22_queue.out.log' `
                                  -Pattern '\[v22\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v23] v22 did not finish cleanly within $MaxWaitMin min; not starting v23"
    exit 0
}
Write-Output "[v23] v22 finished; starting fire-prior run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v23_firepri_s$sd.json"
    $ckpt = "checkpoints\best_actor_v23_firepri_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v23_firepri_s$sd.out.log"
    Write-Output "[v23] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 --init_fire_logit 1.5 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v23] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

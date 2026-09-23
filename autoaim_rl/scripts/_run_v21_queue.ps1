# v21 = the v9 recipe with a *good starting mean*: zero-initialised aim head (no --random_init_aim,
# which is the default zero_init_aim=True) plus a small exploration std (0.05 m, clamped at 0.10).
#
# Evidence chain that leads here (all measured today):
#   * delta=0 beats every trained checkpoint on 4 of 5 scenarios (19.8 vs 14.8 hits/episode), so the
#     good mean is known;
#   * random-init heads start 0.2-0.5 m off and never recover: v17 (random init + std 0.05) had
#     collapsed to hit=0.000 by iteration 111, and v12 (random init + cap 0.15 < std 0.3) to 0.05;
#   * v9's std of 0.3 m (4.4x the plate half-width) is what let random-init runs wander into a
#     half-decent mean, at the cost of a noise-dominated aim gradient.
# So: start at the good mean and explore locally.  Everything else is the v9 recipe.
#
# Safety: no chain parent -- this queue is the new head of the chain.
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
Write-Output "[v21] zero-init head + small std; start $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v21_zero_s$sd.json"
    $ckpt = "checkpoints\best_actor_v21_zero_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v21_zero_s$sd.out.log"
    Write-Output "[v21] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v21] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

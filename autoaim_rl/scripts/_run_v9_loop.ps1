# v9 = v2 recipe (absolute action, random init aim) + success-threshold curriculum
# (threshold x0.65, cap 60) so the *judgment* drives stage promotion, not the safety valve.
# Sequential multi-seed driver; one 3060, so runs stay serial.
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Join-Path $PSScriptRoot '..')
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v9_s$sd.json"
    $ckpt = "checkpoints\best_actor_v9_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v9_s$sd.out.log"
    Write-Output "[v9] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --absolute_action --random_init_aim --stage_cap 60 --stage_threshold_scale 0.65 `
        --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v9] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

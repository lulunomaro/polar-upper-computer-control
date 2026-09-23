# v34 = v25 recipe (ring base, zero-init head, small std) + --dr_extra: the DR axes that were
# configured in configs/domain_randomization.yaml but never wired into the twin (goal 12):
# PID-gain-equivalent +-20% on bandwidth/accel, muzzle dispersion 0-3 mrad, 2% gross outliers.
#
# Goal 13 wants the strong-DR stages to actually be strong before anything is called "robust"; this
# run measures what those three axes cost a policy that was trained without them, and whether the
# recipe still lands on its base with them on.
#
# Safety: starts only after the v33 queue printed "[v33] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 180
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v33_queue.out.log' `
                                  -Pattern '\[v33\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v34] v33 did not finish cleanly within $MaxWaitMin min; not starting v34"
    exit 0
}
Write-Output "[v34] v33 finished; starting extra-DR run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v34_drextra_s$sd.json"
    $ckpt = "checkpoints\best_actor_v34_drextra_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v34_drextra_s$sd.out.log"
    Write-Output "[v34] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --dr_extra `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v34] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

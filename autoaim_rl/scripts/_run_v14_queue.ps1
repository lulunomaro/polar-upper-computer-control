# v14 = v9 recipe + the aim-quality term with a tolerance *inside* the plate (0.03 m), not the 0.15 m
# plateau v11 used.  Measured: with 0.15 m the head still settled at |delta| ~0.31 m and zeroing the
# correction was still better at 0/10 rad/s (0.833/0.419 vs 0.509/0.365), i.e. the reward was
# saturated exactly where the head lives and could not price the error it was making.
#
# Safety: starts only after the v13 queue printed "[v13] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v13_queue.out.log' `
                                  -Pattern '\[v13\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v14] v13 did not finish cleanly within $MaxWaitMin min; not starting v14"
    exit 0
}
Write-Output "[v14] v13 finished; starting tight-aim-shaping run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v14_tight_s$sd.json"
    $ckpt = "checkpoints\best_actor_v14_tight_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v14_tight_s$sd.out.log"
    Write-Output "[v14] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --aim_shaping_weight 0.05 --aim_shaping_tol 0.03 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v14] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

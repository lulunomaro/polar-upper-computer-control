# v35 = v25 recipe + the two target-generator options of goal 9 that the twin was missing:
#   --two_plate_frac 0.3  (30% of targets carry only 2 armor plates)
#   --spin_accel_max 6.0  (|omega dot| up to 6 rad/s^2, so the ring ramps during an episode)
# plus --dr_extra (the DR axes wired today).  This is the "scenario breadth" arm: the goal's stages
# 3-6 ask for spin + translation + reversal + acceleration, not just constant spin.
#
# Safety: starts only after the v34 queue printed "[v34] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v34_queue.out.log' `
                                  -Pattern '\[v34\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v35] v34 did not finish cleanly within $MaxWaitMin min; not starting v35"
    exit 0
}
Write-Output "[v35] v34 finished; starting scenario-breadth run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v35_breadth_s$sd.json"
    $ckpt = "checkpoints\best_actor_v35_breadth_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v35_breadth_s$sd.out.log"
    Write-Output "[v35] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 `
        --dr_extra --two_plate_frac 0.3 --spin_accel_max 6.0 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v35] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

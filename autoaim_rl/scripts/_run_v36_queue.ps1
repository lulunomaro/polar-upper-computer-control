# v36 = v25 recipe (ring base, zero-init head, small std) + --motion_curriculum: the target starts
# static, then translates at constant velocity, then moves "complexly" (random acceleration), and the
# motion only rises when the *success* gate advances the stage (goal 16).  This is the first arm where
# baseline A's premise (a translating target) is actually true in the training distribution.
#
# Safety: starts only after the v35 queue printed "[v35] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v35_queue.out.log' `
                                  -Pattern '\[v35\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v36] v35 did not finish cleanly within $MaxWaitMin min; not starting v36"
    exit 0
}
Write-Output "[v36] v35 finished; starting motion-curriculum run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v36_motion_s$sd.json"
    $ckpt = "checkpoints\best_actor_v36_motion_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v36_motion_s$sd.out.log"
    Write-Output "[v36] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --motion_curriculum `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v36] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

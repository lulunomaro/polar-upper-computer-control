# v26 = v25 recipe (ring base) + a price on the hit-point correction (-0.05*|delta|^2), fixed std.
#
# v12 tried "penalty + tight cap" and collapsed, but that collapse is explained by the cap (0.15 m)
# sitting *below* the 0.3 m exploration std, which biases every update; the std defect is fixed now and
# the cap stays at 0.5 m here.  The mechanism this tests: at 15-20 rad/s the actor's own correction is
# worse than the analytic base, so the trigger learns to hold fire (it leaves ~+29 raw reward on the
# table).  Pricing the correction should push the head back towards the base, which makes firing
# profitable again.
#
# Safety: starts only after the v25 queue printed "[v25] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v25_queue.out.log' `
                                  -Pattern '\[v25\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v26] v25 did not finish cleanly within $MaxWaitMin min; not starting v26"
    exit 0
}
Write-Output "[v26] v25 finished; starting correction-cost run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v26_cost_s$sd.json"
    $ckpt = "checkpoints\best_actor_v26_cost_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v26_cost_s$sd.out.log"
    Write-Output "[v26] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --correction_penalty 0.05 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v26] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

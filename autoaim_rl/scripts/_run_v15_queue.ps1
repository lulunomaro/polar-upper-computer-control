# v15 = v9 recipe + an aim warm-up: for the first 150 iterations the policy emits NO hit-point
# correction (aim head masked, and a zero mask also kills its gradient) while the trigger, the GRU
# state estimate and the value function are learnt on top of the analytic base; then the head is
# re-zeroed and opened for the remaining 350 iterations.
#
# Rationale (measured, all on the same harness): with the correction forced to zero the same
# checkpoints score 0.833/0.419 at 0/10 rad/s against 0.532/0.330 with it, and every attempt to make
# the head useful by changing the base (v10) or adding reward terms (v11) left |delta| at ~0.2-0.3 m.
# So the head is opened only after the rest of the policy is worth something.
#
# Safety: starts only after the v14 queue printed "[v14] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$Warmup = 150,
    [int]$MaxWaitMin = 90
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v14_queue.out.log' `
                                  -Pattern '\[v14\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v15] v14 did not finish cleanly within $MaxWaitMin min; not starting v15"
    exit 0
}
Write-Output "[v15] v14 finished; starting aim-warmup run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v15_warm_s$sd.json"
    $ckpt = "checkpoints\best_actor_v15_warm_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v15_warm_s$sd.out.log"
    Write-Output "[v15] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --aim_warmup_iters $Warmup `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v15] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

# v22 = zero-init head with the *default* std (0.3 m), chained after v21.
# v21 isolates "good mean + small std"; v22 isolates "good mean + the std v2-v11 actually used", so
# the pair separates the two ingredients instead of changing both at once.
# Safety: starts only after the v21 queue printed "[v21] seed=11 exit=0".
param(
    [string]$Python = 'D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe',
    [int[]]$Seeds = @(7, 11),
    [int]$Iterations = 500,
    [int]$NumEnvs = 256,
    [int]$MaxWaitMin = 60
)
$ErrorActionPreference = 'Continue'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..'))
$deadline = (Get-Date).AddMinutes($MaxWaitMin)
$done = $false
do {
    Start-Sleep -Seconds 30
    $done = [bool](Select-String -Path 'evaluation\reports\_v21_queue.out.log' `
                                  -Pattern '\[v21\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v22] v21 did not finish cleanly within $MaxWaitMin min; not starting v22"
    exit 0
}
Write-Output "[v22] v21 finished; starting zero-init + default-std run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v22_zeroBigStd_s$sd.json"
    $ckpt = "checkpoints\best_actor_v22_zeroBigStd_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v22_zeroBigStd_s$sd.out.log"
    Write-Output "[v22] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead cv --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v22] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

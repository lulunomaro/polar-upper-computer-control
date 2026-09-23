# v12 = v9 recipe + a price on the correction itself (-w*|delta|^2) and a tighter hard cap.
# Attribution: v11 changes only the dense aim-quality reward, v12 changes only the correction cost,
# both against the same v9 baseline.  Rationale (measured): with the correction forced to zero the
# same checkpoint scores 0.833/0.419/0.259 (0/10/20 rad/s) vs 0.532/0.330/0.266 with it, and MuJoCo
# agrees (delta=0 0.385 vs learned 0.12), so the head must be pushed towards "no correction unless
# it buys a hit" rather than told nothing about the magnitude.
#
# Safety: starts only after the v11 queue printed "[v11] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v11_queue.out.log' `
                                  -Pattern '\[v11\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v12] v11 did not finish cleanly within $MaxWaitMin min; not starting v12"
    exit 0
}
Write-Output "[v12] v11 finished; starting correction-cost run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v12_cost_s$sd.json"
    $ckpt = "checkpoints\best_actor_v12_cost_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v12_cost_s$sd.out.log"
    Write-Output "[v12] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --correction_penalty 0.05 --max_correction 0.15 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v12] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

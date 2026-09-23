# v18 = v17 (small aim std) + the tight aim-quality reward (weight 0.05, tolerance 0.03 m).
# With the std fixed, the dense term can actually differentiate: v11's 0.15 m tolerance was wider than
# the head's own error, so it was flat exactly where the policy lived.
# Safety: starts only after the v17 queue printed "[v17] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v17_queue.out.log' `
                                  -Pattern '\[v17\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v18] v17 did not finish cleanly within $MaxWaitMin min; not starting v18"
    exit 0
}
Write-Output "[v18] v17 finished; starting small-std + tight-shaping run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v18_stdshape_s$sd.json"
    $ckpt = "checkpoints\best_actor_v18_stdshape_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v18_stdshape_s$sd.out.log"
    Write-Output "[v18] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --init_noise_std 0.05 --max_noise_std 0.10 `
        --aim_shaping_weight 0.05 --aim_shaping_tol 0.03 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v18] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

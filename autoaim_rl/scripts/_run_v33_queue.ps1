# v33 = v25 recipe (ring base, zero-init head, small std) + a behaviour-cloning pull on the trigger
# towards "fire" (--fire_bc_weight 0.2), which keeps acting for the whole run instead of only at init.
#
# Evidence: with the *same* aim (delta=0 on the ring base) the environment's gate allows 9.1-9.6 shots
# per episode at 15-20 rad/s.  Baseline B fires them and takes 4.5-4.7 hits; the learned trigger fires
# 6.8-7.3 and takes 3.2-3.4 -- and its *rate* is lower too (0.29 vs 0.44), i.e. the moments it picks
# are worse than average.  v23 (an init prior only) was trained back out, so this run keeps a loss
# term on the head.
#
# Safety: starts only after the v32 queue printed "[v32] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v32_queue.out.log' `
                                  -Pattern '\[v32\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v33] v32 did not finish cleanly within $MaxWaitMin min; not starting v33"
    exit 0
}
Write-Output "[v33] v32 finished; starting fire-BC run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v33_firebc_s$sd.json"
    $ckpt = "checkpoints\best_actor_v33_firebc_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v33_firebc_s$sd.out.log"
    Write-Output "[v33] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --base_lead ring --init_noise_std 0.05 --max_noise_std 0.10 --fire_bc_weight 0.2 `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v33] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

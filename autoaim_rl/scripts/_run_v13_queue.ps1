# v13 = v9 recipe + the §13 DR curriculum: dr_scale ramps with the target stage
# (DR0 0.00 -> DR6 1.00, from configs/curriculum.yaml) instead of facing compound strong DR from
# iteration 1.  The YAML ladder existed but nothing applied it -- the twin always ran full DR, which
# is exactly what §13 forbids.  Attribution: v13 is the only run that turns --dr_curriculum on.
#
# Safety: starts only after the v12 queue printed "[v12] seed=11 exit=0".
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
    $done = [bool](Select-String -Path 'evaluation\reports\_v12_queue.out.log' `
                                  -Pattern '\[v12\] seed=11 exit=0' -Quiet -ErrorAction SilentlyContinue)
} while ((-not $done) -and ((Get-Date) -lt $deadline))
if (-not $done) {
    Write-Output "[v13] v12 did not finish cleanly within $MaxWaitMin min; not starting v13"
    exit 0
}
Write-Output "[v13] v12 finished; starting DR-curriculum run $(Get-Date -Format 'HH:mm:ss')"
foreach ($sd in $Seeds) {
    $out  = "evaluation\reports\rl_train_v13_drcur_s$sd.json"
    $ckpt = "checkpoints\best_actor_v13_drcur_s$sd.pt"
    $log  = "evaluation\reports\_rl_train_v13_drcur_s$sd.out.log"
    Write-Output "[v13] seed=$sd start $(Get-Date -Format 'HH:mm:ss') -> $out"
    & $Python scripts\train_recurrent_ppo.py --iterations $Iterations --num-envs $NumEnvs --seed $sd `
        --random_init_aim --base_lead cv --dr_curriculum `
        --stage_cap 60 --stage_threshold_scale 0.65 --out $out --checkpoint $ckpt *>> $log
    Write-Output "[v13] seed=$sd exit=$LASTEXITCODE $(Get-Date -Format 'HH:mm:ss')"
}

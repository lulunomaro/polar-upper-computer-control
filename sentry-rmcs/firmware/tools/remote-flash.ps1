# =============================================================================
#  remote-flash.ps1 —— 从 Windows 开发机 SSH 到 NUC，远程烧录 C 板固件
#
#  和 remote-flash.sh 等价，只是给 Windows 用（不需要 Git Bash / WSL）。
#
#  用法：
#    .\remote-flash.ps1 -Host user@192.168.1.100                 # 烧镜像自带固件
#    .\remote-flash.ps1 -Host user@nuc -List                     # 只看板子状态
#    .\remote-flash.ps1 -Host user@nuc -Fw C:\path\to\other.dfu  # 烧指定固件
#    .\remote-flash.ps1 -Host user@nuc -Yes                      # 不询问
#
#  也可以先设环境变量，省得每次敲：
#    $env:SENTRY_NUC = "user@192.168.1.100"
#    .\remote-flash.ps1
# =============================================================================
[CmdletBinding()]
param(
    [string]$Host = $env:SENTRY_NUC,
    [string]$Container = $(if ($env:SENTRY_CONTAINER) { $env:SENTRY_CONTAINER } else { 'sentry-rmcs' }),
    [string]$Fw,
    [switch]$List,
    [switch]$Yes
)

$ErrorActionPreference = 'Stop'

function Say  { param($m) Write-Host "==> $m" -ForegroundColor Cyan }
function Warn { param($m) Write-Host "[!] $m" -ForegroundColor Yellow }
function Die  { param($m) Write-Host "[x] $m" -ForegroundColor Red; exit 1 }

if (-not $Host) {
    Die "没有指定 NUC。用 -Host user@ip，或者设置 `$env:SENTRY_NUC"
}
if (-not (Get-Command ssh -ErrorAction SilentlyContinue)) {
    Die "本机没有 ssh 客户端（Windows 10+ 自带 OpenSSH，检查是否启用）"
}

Say "NUC = $Host"
Say "容器 = $Container"

# ---- 1. 连通性 ---------------------------------------------------------------
$null = & ssh -o ConnectTimeout=8 -o BatchMode=yes $Host "true" 2>&1
if ($LASTEXITCODE -ne 0) {
    Die @"
ssh 连不上 $Host
  排查：
    1) IP / 用户名对不对
    2) 免密配了吗（ssh-copy-id $Host）
    3) NUC 的 sshd 开了吗（sudo systemctl start ssh）
"@
}

$running = (& ssh $Host "docker inspect -f '{{.State.Running}}' $Container 2>/dev/null || echo missing") -join ''
if ($running.Trim() -ne 'true') {
    Die "容器 $Container 不在运行（状态：$($running.Trim())）。在 NUC 上： docker compose up -d"
}
Say "容器在运行"

# ---- 2. 需要的话把固件拷进去 ------------------------------------------------
$remoteFw = $null
if ($Fw) {
    if (-not (Test-Path -LiteralPath $Fw)) { Die "本机找不到固件：$Fw" }
    $name = Split-Path $Fw -Leaf
    $remoteTmp = "/tmp/$name"
    Say "上传固件 $name -> $Host"
    & scp -q $Fw "${Host}:${remoteTmp}"
    if ($LASTEXITCODE -ne 0) { Die "scp 失败" }
    & ssh $Host "docker cp $remoteTmp ${Container}:/tmp/$name && rm -f $remoteTmp"
    if ($LASTEXITCODE -ne 0) { Die "把固件放进容器失败" }
    $remoteFw = "/tmp/$name"
    Say "固件已放进容器"
} else {
    Say "使用容器自带的固件"
}

# ---- 3. 执行烧录 -------------------------------------------------------------
$args = @()
if ($List) { $args += '--list' }
if ($Yes)  { $args += '--yes' }
if ($remoteFw) { $args += $remoteFw }
$argStr = $args -join ' '

# 需要交互询问时给个 TTY
$sshArgs = @()
if (-not $Yes -and -not $List) { $sshArgs += '-t' }

$cmd = "docker exec -i $Container /opt/sentry/sentry-flash.sh $argStr"
Say "在 NUC 上执行"
& ssh @sshArgs $Host $cmd
$rc = $LASTEXITCODE

if ($rc -eq 0) { Say "远程烧录完成" } else { Warn "远程烧录返回 $rc" }
exit $rc
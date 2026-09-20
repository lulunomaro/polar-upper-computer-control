<#
  make-release.ps1 —— 组装哨兵 RMCS 交付包

  产物：
    <repo>/../release/<TAG>/          解压后的目录树
    <repo>/../release/<TAG>.zip       交付 zip

  用法（PowerShell 7）：
    pwsh -NoProfile -File scripts/make-release.ps1
    pwsh -NoProfile -File scripts/make-release.ps1 -Tag sentry-rmcs-20260920-v3
    pwsh -NoProfile -File scripts/make-release.ps1 -SkipZip      # 只铺目录，不压缩

  依赖：dist/sentry-rmcs-<ver>-amd64.tar.gz 已经用 docker save 导好
        （见 docker/scripts/export-image.sh）
#>
[CmdletBinding()]
param(
    [string]$Tag = 'sentry-rmcs-20260920-v2',
    [string]$ImageTag = 'sentry-rmcs-3.3.0b1-amd64-v2',
    [switch]$SkipZip
)

$ErrorActionPreference = 'Stop'

$Repo = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path          # .../sentry-rmcs
$Root = (Resolve-Path (Join-Path $Repo '..')).Path                  # 工作区根
$Out  = Join-Path $Root "release\$Tag"
$Tpl  = Join-Path $Repo 'release-templates'

Write-Host "==> 源仓库: $Repo"
Write-Host "==> 输出:   $Out"

# ---------------------------------------------------------------------------
# 0. 前置检查
# ---------------------------------------------------------------------------
$img = Join-Path $Repo "dist\$ImageTag.tar.gz"
if (-not (Test-Path $img)) {
    throw "找不到 $img`n请先跑 docker/scripts/export-image.sh 导出镜像。"
}
"$img", "$(Join-Path $Repo 'docs\AIM_SAFETY.md')" | ForEach-Object {
    if (-not (Test-Path $_)) { throw "缺少必需文件: $_" }
}

foreach ($t in '00-先读我.md', '01-C板烧录-README.md', '02-NUC部署-README.md') {
    if (-not (Test-Path (Join-Path $Tpl $t))) { throw "缺少模板: $t" }
}

# ---------------------------------------------------------------------------
# 1. 清空并重建输出目录（只删自己刚算出来的 $Out，且必须在 release\ 下）
# ---------------------------------------------------------------------------
$releaseRoot = (Resolve-Path (Join-Path $Root 'release')).Path
if (-not $Out.StartsWith($releaseRoot, [System.StringComparison]::OrdinalIgnoreCase)) {
    throw "拒绝操作：$Out 不在 $releaseRoot 下"
}
if (Test-Path -LiteralPath $Out) {
    Remove-Item -LiteralPath $Out -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $Out | Out-Null

function Copy-Tree([string]$From, [string]$To) {
    if (-not (Test-Path $From)) { throw "源目录不存在: $From" }
    New-Item -ItemType Directory -Force -Path $To | Out-Null
    Copy-Item -Path (Join-Path $From '*') -Destination $To -Recurse -Force
}

# ---------------------------------------------------------------------------
# 2. 00-先读我.md
# ---------------------------------------------------------------------------
Copy-Item -LiteralPath (Join-Path $Tpl '00-先读我.md') -Destination (Join-Path $Out '00-先读我.md')

# ---------------------------------------------------------------------------
# 3. 01-C板烧录/
# ---------------------------------------------------------------------------
$f1 = Join-Path $Out '01-C板烧录'
New-Item -ItemType Directory -Force -Path $f1 | Out-Null
Copy-Item -LiteralPath (Join-Path $Tpl '01-C板烧录-README.md') -Destination (Join-Path $f1 'README.md')
Copy-Tree (Join-Path $Repo 'firmware\c_board')           (Join-Path $f1 'firmware')
Copy-Tree (Join-Path $Repo 'firmware\tools')             (Join-Path $f1 'tools')
Copy-Tree (Join-Path $Repo 'firmware\legacy-cboard-fix') (Join-Path $f1 'legacy-cboard-fix')

# ---------------------------------------------------------------------------
# 4. 02-NUC部署/
# ---------------------------------------------------------------------------
$f2 = Join-Path $Out '02-NUC部署'
New-Item -ItemType Directory -Force -Path $f2 | Out-Null
Copy-Item -LiteralPath (Join-Path $Tpl '02-NUC部署-README.md') -Destination (Join-Path $f2 'README.md')
Copy-Item -LiteralPath $img -Destination (Join-Path $f2 "$ImageTag.tar.gz")

$d2 = Join-Path $f2 'docker'
New-Item -ItemType Directory -Force -Path $d2 | Out-Null
foreach ($n in 'docker-compose.yml', '.env', 'entrypoint.sh', 'Dockerfile') {
    Copy-Item -LiteralPath (Join-Path $Repo "docker\$n") -Destination (Join-Path $d2 $n)
}
Copy-Tree (Join-Path $Repo 'docker\scripts') (Join-Path $d2 'scripts')

# ★ NUC 侧重编译工作流：源码 + rebuild.sh
#   改 ROS2 代码时不用重建镜像，在 NUC 上跑 ./rebuild.sh 即可（约 35 秒）
Copy-Tree (Join-Path $Repo 'ros2_ws\src') (Join-Path $f2 'src')
Copy-Item -LiteralPath (Join-Path $Repo 'docker\rebuild.sh') -Destination (Join-Path $f2 'rebuild.sh')
Copy-Item -LiteralPath (Join-Path $Repo 'sentry-safe-off.sh') -Destination (Join-Path $f2 'sentry-safe-off.sh')
Copy-Tree (Join-Path $Repo 'docs')           (Join-Path $f2 'docs')

# ---------------------------------------------------------------------------
# 5. 完整性清单
# ---------------------------------------------------------------------------
$files = Get-ChildItem -Path $Out -Recurse -File |
         Where-Object { $_.Name -ne 'SHA256SUMS.txt' } |
         Sort-Object FullName
$lines = foreach ($f in $files) {
    $h = (Get-FileHash -LiteralPath $f.FullName -Algorithm SHA256).Hash.ToLower()
    $rel = $f.FullName.Substring($Out.Length + 1).Replace('\', '/')
    "$h  $rel"
}
$sumPath = Join-Path $Out 'SHA256SUMS.txt'
[System.IO.File]::WriteAllText($sumPath, (($lines -join "`n") + "`n"), (New-Object System.Text.UTF8Encoding($false)))

Write-Host "==> 文件数: $($files.Count)"
Write-Host "==> 目录大小: $([math]::Round(((Get-ChildItem $Out -Recurse -File | Measure-Object Length -Sum).Sum / 1MB), 1)) MB"

# ---------------------------------------------------------------------------
# 6. zip
# ---------------------------------------------------------------------------
if (-not $SkipZip) {
    $zip = Join-Path $releaseRoot "$Tag.zip"
    if (Test-Path -LiteralPath $zip) { Remove-Item -LiteralPath $zip -Force }
    Write-Host "==> 压缩中（约 320 MB，需要几分钟）..."
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [System.IO.Compression.ZipFile]::CreateFromDirectory(
        $Out, $zip, [System.IO.Compression.CompressionLevel]::Optimal, $true)
    $sw.Stop()
    $zipMB = [math]::Round((Get-Item -LiteralPath $zip).Length / 1MB, 1)
    Write-Host "==> zip: $zip  ($zipMB MB, $([math]::Round($sw.Elapsed.TotalSeconds,1)) s)"
}

Write-Host ""
Write-Host "完成。交付物："
Write-Host "  目录: $Out"
if (-not $SkipZip) { Write-Host "  zip : $(Join-Path $releaseRoot "$Tag.zip")" }
Write-Host ""
Write-Host "提示：Windows 打的 zip 不保留 Unix 执行位，"
Write-Host "      NUC 上解压后请先 chmod +x（见 00-先读我.md）。"
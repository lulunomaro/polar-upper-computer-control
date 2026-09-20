# =============================================================================
#  Windows 下用 dfu-util 烧 RMCS C 板
#
#  用法： .\flash-dfu.ps1 -Dfu .\librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu
#
#  需要 dfu-util.exe 在 PATH 里（或 -DfuUtil 指定完整路径）
#  下载： https://dfu-util.sourceforge.net/releases/
# =============================================================================
param(
    [Parameter(Mandatory = $true)][string]$Dfu,
    [string]$DfuUtil = "dfu-util",
    [string]$VidPid  = "a11c:d401",
    [string]$Addr    = "0x08010000"
)

if (-not (Test-Path -LiteralPath $Dfu)) {
    Write-Error "找不到固件文件: $Dfu"
    exit 1
}

Write-Host "==> 查找 DFU 设备 $VidPid"
$list = & $DfuUtil -d $VidPid -l 2>&1 | Out-String
if ($list -notmatch [regex]::Escape($VidPid)) {
    Write-Warning "找不到 DFU 设备。检查："
    Write-Warning "  1) C 板是否进入 DFU 模式"
    Write-Warning "  2) 设备管理器里是否能看到该 USB 设备"
    Write-Warning "  3) 是否需要管理员权限运行本脚本"
    exit 1
}

Write-Host "==> 烧写 $(Split-Path $Dfu -Leaf) -> $Addr"
& $DfuUtil -d $VidPid -a 0 -s "${Addr}:leave" -D $Dfu
if ($LASTEXITCODE -ne 0) {
    Write-Error "dfu-util 失败，退出码 $LASTEXITCODE"
    exit $LASTEXITCODE
}

Write-Host ""
Write-Host "==> 完成。板子应该已经重启进应用固件。"
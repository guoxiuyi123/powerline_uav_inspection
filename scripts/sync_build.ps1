<#
.SYNOPSIS
    一键同步 powerline_uav_inspection 源码到 WSL 独立工作空间 ~/powerline_uav_ws 并执行 colcon build。
.PARAMETER Clean
    清理 ~/powerline_uav_ws 下的 build / install / log 后重新全量编译。
.PARAMETER Packages
    仅编译指定的功能包名列表（对应 colcon build --packages-select）。
#>
param(
    [switch]$Clean,
    [string[]]$Packages = @()
)

$ErrorActionPreference = "Continue"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ShPathWin = Join-Path $ScriptDir "sync_build.sh"

if (-not (Test-Path $ShPathWin)) {
    Write-Host "[错误] 未找到脚本: $ShPathWin" -ForegroundColor Red
    exit 1
}

# 将 sync_build.sh 规范化为无 BOM UTF-8 + LF
$ShContent = [System.IO.File]::ReadAllText($ShPathWin) -replace "`r`n", "`n"
$Utf8NoBom = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($ShPathWin, $ShContent, $Utf8NoBom)

$Drive = $ShPathWin.Substring(0, 1).ToLower()
$RestPath = $ShPathWin.Substring(2).Replace("\", "/")
$ShPathWsl = "/mnt/$Drive$RestPath"

$ArgsList = @()
if ($Clean) {
    $ArgsList += "--clean"
}
if ($Packages.Count -gt 0) {
    $ArgsList += $Packages
}

Write-Host ">>> 正在调用 WSL2 (Ubuntu-24.04) 同步并编译 powerline_uav_ws..." -ForegroundColor Cyan

$ErrorActionPreference = "Continue"
& wsl -d Ubuntu-24.04 -- bash $ShPathWsl @ArgsList 2>&1 | ForEach-Object {
    $line = if ($_ -is [System.Management.Automation.ErrorRecord]) {
        $_.Exception.Message
    } else {
        $_.ToString()
    }
    if ($line -and ($line -notmatch "wsl:\s*.*localhost|localhost\s*.*WSL|NAT")) {
        Write-Host $line
    }
}
$ExitCode = $LASTEXITCODE

if ($ExitCode -ne 0) {
    Write-Host ""
    Write-Host "[失败] 同步或编译出错（退出码: $ExitCode）。请根据上方输出排查问题。" -ForegroundColor Red
    exit $ExitCode
}

Write-Host ""
Write-Host "[完成] 同步与编译成功！" -ForegroundColor Green
Write-Host "在 WSL 终端中执行以下命令即可运行节点：" -ForegroundColor Yellow
Write-Host "  source /opt/ros/jazzy/setup.bash && source ~/powerline_uav_ws/install/setup.bash" -ForegroundColor White

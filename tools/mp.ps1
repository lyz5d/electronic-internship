<#
.SYNOPSIS
    MicroPython (Pyboard) CLI helper using workspace .venv\Scripts\mpremote.exe
.EXAMPLE
    .\scripts\mp.ps1 info
    .\scripts\mp.ps1 ls
    .\scripts\mp.ps1 run Projects\01_led_and_button\main.py
    .\scripts\mp.ps1 deploy Projects\01_led_and_button\main.py
    .\scripts\mp.ps1 cp Projects\lib\mmppuu6500.py :mmppuu6500.py
    .\scripts\mp.ps1 reset
    .\scripts\mp.ps1 repl
#>
param(
    [Parameter(Position = 0)]
    [ValidateSet('info', 'ls', 'run', 'deploy', 'cp', 'rm', 'reset', 'repl', 'raw')]
    [string]$Command = 'info',

    [Parameter(Position = 1)]
    [string]$Arg1,

    [Parameter(Position = 2)]
    [string]$Arg2,

    [string]$Port = ''
)

$ErrorActionPreference = 'Stop'
$RepoRoot = Split-Path -Parent $PSScriptRoot
$Mpremote = Join-Path $RepoRoot '.venv\Scripts\mpremote.exe'

if (-not (Test-Path $Mpremote)) {
    Write-Error "未找到 $Mpremote，请先在工作区安装依赖：.venv\Scripts\python.exe -m pip install -r requirements.txt"
    exit 1
}

function Find-PyboardPort {
    $lines = & $Mpremote devs 2>$null
    foreach ($line in $lines) {
        if ($line -match '^(COM\d+)\s+\S+\s+f055:') {
            return $Matches[1]
        }
    }
    return $null
}

if (-not $Port) {
    $Port = Find-PyboardPort
    if (-not $Port) {
        Write-Error "未检测到 MicroPython 主控板串口（VID_F055）。请检查 USB 连接或手动传 -Port COMx。"
        exit 1
    }
}

Write-Host "[mp] Target port: $Port" -ForegroundColor Cyan

switch ($Command) {
    'info' {
        $expr = "import sys, os, gc; print('UNAME:', os.uname()); print('IMPL:', sys.implementation); print('MEM_FREE:', gc.mem_free(), 'MEM_ALLOC:', gc.mem_alloc()); print('FLASH_FILES:', os.listdir('/flash'))"
        & $Mpremote connect $Port exec $expr
    }
    'ls' {
        & $Mpremote connect $Port fs ls
    }
    'run' {
        if (-not $Arg1) { Write-Error "用法: .\scripts\mp.ps1 run <本地脚本路径>"; exit 1 }
        & $Mpremote connect $Port run $Arg1
    }
    'deploy' {
        if (-not $Arg1) { Write-Error "用法: .\scripts\mp.ps1 deploy <本地脚本路径>"; exit 1 }
        & $Mpremote connect $Port fs cp $Arg1 :main.py + reset
    }
    'cp' {
        if (-not $Arg1 -or -not $Arg2) { Write-Error "用法: .\scripts\mp.ps1 cp <源> <目标>"; exit 1 }
        & $Mpremote connect $Port fs cp $Arg1 $Arg2
    }
    'rm' {
        if (-not $Arg1) { Write-Error "用法: .\scripts\mp.ps1 rm <:板载文件名>"; exit 1 }
        & $Mpremote connect $Port fs rm $Arg1
    }
    'reset' {
        & $Mpremote connect $Port soft-reset
    }
    'repl' {
        & $Mpremote connect $Port repl
    }
    'raw' {
        if (-not $Arg1) { Write-Error "用法: .\scripts\mp.ps1 raw <python表达式>"; exit 1 }
        & $Mpremote connect $Port exec $Arg1
    }
}

if ($LASTEXITCODE -ne 0) {
    Write-Host "[提示] 若提示串口拒绝访问 (Access is denied / PermissionError)，请先关闭 Mu 编辑器或其它串口助手。" -ForegroundColor Yellow
    exit $LASTEXITCODE
}

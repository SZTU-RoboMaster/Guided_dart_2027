# @file flash_swd.ps1
# @brief 通过 ST-Link/OpenOCD 把普通 App 镜像烧录到内部 Flash 起始地址。
# @details 镜像固定写入 0x08000000；本脚本会改写内部 Flash。
# @author Guided Dart 项目维护者
# @date 2026-10-07
# @version 1.1
param(
    [string]$Image = "",
    [string]$Python = "python",
    [string]$OpenOcd = "",
    [string]$Interface = "interface/stlink.cfg",
    [string]$Target = "target/stm32g4x.cfg"
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($Image)) {
    $Image = Join-Path $Root "out\firmware\Guided_dart_app.bin"
}
if (-not [System.IO.Path]::IsPathRooted($Image)) {
    $Image = Join-Path $Root $Image
}
if (-not (Test-Path -LiteralPath $Image)) {
    throw "Firmware image not found: $Image. Run build_all.ps1 first."
}
$Image = (Resolve-Path -LiteralPath $Image).Path
if ([System.IO.Path]::GetExtension($Image) -ne ".bin") {
    throw "SWD programming requires a BIN image: $Image"
}
$ImageSize = (Get-Item -LiteralPath $Image).Length
if ($ImageSize -lt 8 -or $ImageSize -gt 0x20000) {
    throw "镜像大小错误：$Image ($ImageSize bytes)"
}
& $Python (Join-Path $Root "tools\guided_dart_tool.py") verify-app $Image
if ($LASTEXITCODE -ne 0) { throw "App image verification failed." }

if ([string]::IsNullOrWhiteSpace($OpenOcd)) {
    $command = Get-Command openocd -ErrorAction SilentlyContinue
    if ($command) {
        $OpenOcd = $command.Source
    } else {
        $OpenOcd = "D:\JetBrains\CLion 2023.3.5\OpenOCD-20231002-0.12.0\bin\openocd.exe"
    }
}
if (-not (Test-Path -LiteralPath $OpenOcd)) {
    throw "OpenOCD not found: $OpenOcd"
}

$ImageForOpenOcd = $Image -replace '\\', '/'
Write-Host "Programming App at 0x08000000: $Image"
& $OpenOcd -f $Interface -f $Target -c "program `"$ImageForOpenOcd`" 0x08000000 verify reset exit"
if ($LASTEXITCODE -ne 0) {
    throw "OpenOCD programming failed. Check ST-Link, target voltage and SWD wiring."
}
Write-Host "SWD programming completed."

# @file build_all.ps1
# @brief 构建普通 App、运行离线测试并校验固件镜像。
# @details App 从内部 Flash 0x08000000 启动，可直接通过 SWD 或调试器烧录。
# @author Guided Dart 项目维护者
# @date 2026-10-07
# @version 1.1
# @note 本脚本不烧录目标板，也不打包上位机安装程序。
param(
    [string]$Configuration = "Release",
    [string]$Generator = "Ninja",
    [string]$Toolchain = "",
    [string]$Python = "python"
)

$ErrorActionPreference = "Stop"
$Root = $PSScriptRoot
$App = $Root
$BuildRoot = Join-Path $Root "out\build"
$ArtifactRoot = Join-Path $Root "out\firmware"
$AppBuild = Join-Path $BuildRoot "app"

if ([string]::IsNullOrWhiteSpace($Toolchain)) {
    $armGcc = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
    if ($armGcc) {
        $Toolchain = $armGcc.Source
    } else {
        $candidates = @(
            (Join-Path ${env:ProgramFiles} "GNU Tools ARM Embedded\arm-none-eabi\bin\arm-none-eabi-gcc.exe"),
            "D:\STM32CubeCLT_1.19.0\GNU-tools-for-STM32\bin\arm-none-eabi-gcc.exe",
            "D:\JetBrains\CLion 2023.3.5\arm-gnu-toolchain-13.2.Rel1-mingw-w64-i686-arm-none-eabi\bin\arm-none-eabi-gcc.exe"
        )
        $Toolchain = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    }
}
if ([string]::IsNullOrWhiteSpace($Toolchain) -or -not (Test-Path $Toolchain)) {
    throw "arm-none-eabi-gcc not found; specify -Toolchain."
}
$ToolchainArgs = @("-DCMAKE_C_COMPILER=$Toolchain", "-DCMAKE_ASM_COMPILER=$Toolchain")

New-Item -ItemType Directory -Force -Path $BuildRoot, $ArtifactRoot | Out-Null
foreach ($StaleName in @("Guided_dart_bootloader.bin", "Guided_dart_bootloader.elf",
                           "Guided_dart_initial_full.bin", "Guided_dart_initial_full.elf",
                           "Guided_dart_app_swd.bin")) {
    $StalePath = Join-Path $ArtifactRoot $StaleName
    if (Test-Path -LiteralPath $StalePath) {
        Remove-Item -LiteralPath $StalePath -Force
    }
}

Write-Host "[1/4] Configure and build App"
cmake -S $App -B $AppBuild -G $Generator "-DCMAKE_BUILD_TYPE=$Configuration" @ToolchainArgs
if ($LASTEXITCODE -ne 0) { throw "App CMake configure failed." }
cmake --build $AppBuild --parallel 8
if ($LASTEXITCODE -ne 0) { throw "App build failed." }

Write-Host "[2/4] Run host-side protocol checks"
& $Python (Join-Path $Root "tools\test_protocol.py")
if ($LASTEXITCODE -ne 0) { throw "Protocol test failed." }
& $Python (Join-Path $Root "tools\test_lora_profiles.py")
if ($LASTEXITCODE -ne 0) { throw "LoRa profile test failed." }
$HostGcc = Get-Command gcc -ErrorAction SilentlyContinue
if ($HostGcc) {
    # 避免其他 MSYS 目录中的同名 DLL 干扰主机测试编译器。
    $env:PATH = "$(Split-Path -Parent $HostGcc.Source);$env:PATH"
    & $Python (Join-Path $Root "tools\test_attitude_policy.py")
    if ($LASTEXITCODE -ne 0) { throw "AHRS policy comparison failed." }
    $LogTest = Join-Path $BuildRoot "imu_log_test.exe"
    & $HostGcc.Source -std=c11 -O0 -Wall -Wextra -Werror `
        '-DIMU_LOG_REGION_SIZE=0x3000UL' `
        "-I$(Join-Path $Root 'tools\test_stubs')" "-I$(Join-Path $App 'component')" `
        (Join-Path $App 'component\imu_log.c') `
        (Join-Path $App 'component\lora_protocol.c') `
        (Join-Path $Root 'tools\test_imu_log.c') -o $LogTest
    if ($LASTEXITCODE -ne 0) { throw "IMU log host test build failed." }
    & $LogTest
    if ($LASTEXITCODE -ne 0) { throw "IMU log host test failed." }
}

Write-Host "[3/4] Export App firmware images"
Copy-Item -LiteralPath (Join-Path $AppBuild "Guided_dart_2027.bin") -Destination (Join-Path $ArtifactRoot "Guided_dart_app.bin") -Force
Copy-Item -LiteralPath (Join-Path $AppBuild "Guided_dart_2027.elf") -Destination (Join-Path $ArtifactRoot "Guided_dart_app.elf") -Force

Write-Host "[4/4] Verify firmware image"
& $Python (Join-Path $Root "tools\guided_dart_tool.py") verify-app (Join-Path $ArtifactRoot "Guided_dart_app.bin")
if ($LASTEXITCODE -ne 0) { throw "Image verification failed." }
Write-Host "Build completed: $ArtifactRoot"

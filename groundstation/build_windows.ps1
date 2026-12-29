param(
    [string]$Python = "python"
)

$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
$Root = Split-Path -Parent $PSScriptRoot
$Output = Join-Path $Root "out\groundstation"
$Work = Join-Path $Root "out\build-groundstation"
New-Item -ItemType Directory -Force -Path $Output, $Work | Out-Null
$Exe = Join-Path $Output "GuidedDartGroundStation.exe"
if (Test-Path -LiteralPath $Exe) {
    # 上一次构建会把 EXE 标为 Medium；受限构建环境必须先还原标签再替换，
    # 否则 PyInstaller 覆盖旧文件时会报“拒绝访问”。
    & icacls $Exe /setintegritylevel Low | Out-Null
    Remove-Item -LiteralPath $Exe -Force
}
& $Python -m PyInstaller --noconfirm --clean --onefile --windowed `
    --distpath $Output --workpath $Work --specpath $Work `
    --paths $Root --hidden-import lora_profiles --hidden-import hid `
    --collect-all pyocd --collect-all cmsis_pack_manager --collect-all libusb_package `
    --runtime-tmpdir "%LOCALAPPDATA%" `
    --name GuidedDartGroundStation main.py
if ($LASTEXITCODE -ne 0) { throw "Groundstation packaging failed." }

# 单文件 EXE 会继承所在目录的强制完整性级别。在低完整性构建沙箱中，
# 引导器无法在普通用户的临时目录中解包；这里只将刚生成的 EXE 提升回
# 普通用户的 Medium 标签，不修改目录权限，也不改变程序运行逻辑。
& icacls $Exe /setintegritylevel Medium | Out-Host
if ($LASTEXITCODE -ne 0) {
    Write-Warning "无法设置 EXE 的完整性标签。若从受限目录启动提示“无法创建临时目录”，请将 EXE 复制到普通用户目录后再运行。"
}
Write-Host "Groundstation generated: $Exe"

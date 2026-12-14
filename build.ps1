# build.ps1 — 编译 esp32_can_lab
#
# 用法:
#   .\build.ps1
#   .\build.ps1 -BuildDir 'D:\Arduino IDE\ArduinoBuilds\esp32_can_lab_x'
#
# 关键约束（踩过坑，别改）：
#   arduino-cli 的数据目录与 build 输出路径都必须是**纯 ASCII**，
#   否则 xtensa 链接器会报 cannot find -lxtensa / cannot open output file ...elf。
#   这就是本工程放在 D:\Arduino IDE\ 而不是工作区中文路径下的原因。

param(
    [string]$BuildDir = 'D:\Arduino IDE\ArduinoBuilds\esp32_can_lab'
)

$ErrorActionPreference = 'Stop'

$CLI = 'D:\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'
$SKETCH = $PSScriptRoot
$FQBN = 'esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,FlashMode=qio,CPUFreq=240,PartitionScheme=app3M_fat9M_16MB,UploadSpeed=921600'

if (-not (Test-Path $CLI)) {
    Write-Error "找不到 arduino-cli: $CLI`n请确认 Arduino IDE 装在 D:\Arduino IDE\"
}

$env:ARDUINO_DIRECTORIES_DATA = 'D:\Arduino IDE\Arduino15'
$env:ARDUINO_DIRECTORIES_USER = 'D:\Arduino IDE\sketchbook'

Write-Host "编译 $SKETCH" -ForegroundColor Cyan
& $CLI compile --fqbn $FQBN --build-path $BuildDir --warnings default $SKETCH
if ($LASTEXITCODE -ne 0) {
    Write-Error "编译失败 (exit $LASTEXITCODE)"
}

$bin = Join-Path $BuildDir 'esp32_can_lab.ino.bin'
if (Test-Path $bin) {
    $len = (Get-Item $bin).Length
    $sha = (Get-FileHash $bin -Algorithm SHA256).Hash.ToLower()
    Write-Host ""
    Write-Host "产物: $bin" -ForegroundColor Green
    Write-Host "  size   = $len bytes"
    Write-Host "  sha256 = $sha"
}

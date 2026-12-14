# upload.ps1 — 烧录 esp32_can_lab 到板子
#
# 用法:
#   .\upload.ps1
#   .\upload.ps1 -Port COM4
#
# 注意: upload 必须带 --build-path，否则会回落到含中文的默认 build 目录，
#       报 "Compiled sketch not found in ..."。见 说明.md 的路径约束。

param(
    [string]$Port = 'COM4',
    [string]$BuildDir = 'D:\Arduino IDE\ArduinoBuilds\esp32_can_lab'
)

$ErrorActionPreference = 'Stop'

$CLI = 'D:\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'
$SKETCH = $PSScriptRoot
$FQBN = 'esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,FlashMode=qio,CPUFreq=240,PartitionScheme=app3M_fat9M_16MB,UploadSpeed=921600'

if (-not (Test-Path $CLI)) {
    Write-Error "找不到 arduino-cli: $CLI"
}

$env:ARDUINO_DIRECTORIES_DATA = 'D:\Arduino IDE\Arduino15'
$env:ARDUINO_DIRECTORIES_USER = 'D:\Arduino IDE\sketchbook'

Write-Host "烧录到 $Port" -ForegroundColor Cyan
& $CLI upload --fqbn $FQBN --port $Port --build-path $BuildDir $SKETCH
if ($LASTEXITCODE -ne 0) {
    Write-Host ""
    Write-Host "烧录失败。常见原因与处理：" -ForegroundColor Yellow
    Write-Host "  - 无法连接：按住 BOOT(GPIO0) -> 点按 RST -> 松开 BOOT，再烧"
    Write-Host "  - 端口被占：关掉 IDE 串口监视器或 tools\can_lab_server.py"
    Write-Error "upload 失败 (exit $LASTEXITCODE)"
}

Write-Host "烧录完成。" -ForegroundColor Green
Write-Host "看串口: .\monitor.ps1  (或起可视化: python tools\can_lab_server.py --serial $Port --port 8090)"

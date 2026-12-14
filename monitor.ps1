# monitor.ps1 — 打开 esp32_can_lab 的串口监视（115200）
#
# 用法:
#   .\monitor.ps1
#   .\monitor.ps1 -Port COM4 -Baud 115200
#
# 提示: 本脚本只读串口。若同时要发命令或看可视化，用 tools\can_lab_server.py。
#       串口是独占的 —— 可视化服务器开着时本脚本会打不开 COM4，反之亦然。
#
# 退出: Ctrl+C

param(
    [string]$Port = 'COM4',
    [int]$Baud = 115200
)

$ErrorActionPreference = 'Stop'

Write-Host "打开 $Port @ $Baud 8N1（Ctrl+C 退出）" -ForegroundColor Cyan
Write-Host "可用命令: s t b<rate> i<id> p<ms> m<loop|bus> f<id> <mask> u<n> r c h" -ForegroundColor DarkGray

# 用 Python 读串口，避免 PowerShell 自带 API 对 CH343 的兼容问题
$py = 'C:\Python315\python.exe'
if (-not (Test-Path $py)) { $py = 'python' }

$script = @'
import sys, time
import serial

port = sys.argv[1]
baud = int(sys.argv[2])

try:
    s = serial.Serial(port, baud, timeout=0.2)
except Exception as e:
    print("打开串口失败:", e)
    print("提示: 端口是否被 IDE 串口监视器 / can_lab_server.py 占用？")
    sys.exit(1)

print("已连接。等待设备输出...\n")
try:
    while True:
        data = s.read(4096)
        if data:
            sys.stdout.buffer.write(data)
            sys.stdout.flush()
        else:
            time.sleep(0.02)
except KeyboardInterrupt:
    print("\n退出。")
finally:
    s.close()
'@

$tmp = Join-Path $env:TEMP 'can_lab_monitor.py'
Set-Content -Path $tmp -Value $script -Encoding UTF8

& $py $tmp $Port $Baud

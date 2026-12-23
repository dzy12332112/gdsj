@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "UART_SELF=%~f0"
set "UART_MODE=%~1"
powershell.exe -NoProfile -Command "$s=[IO.File]::ReadAllText($env:UART_SELF); & ([scriptblock]::Create(($s -split ('#__PS_'+'BODY__#'),2)[1]))"
set "rc=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %rc%
#__PS_BODY__#
$ErrorActionPreference='Stop'
function Find-CH340 {
  $ports=@(Get-CimInstance Win32_PnPEntity -Filter "PNPClass='Ports'" | Where-Object {
    $_.Status -eq 'OK' -and ($_.DeviceID -match '^USB\\VID_1A86&PID_(7523|5523)' -or $_.Name -match 'CH340') -and $_.Name -match '\(COM\d+\)'
  } | ForEach-Object { [regex]::Match($_.Name,'COM\d+').Value } | Sort-Object -Unique)
  $online=[IO.Ports.SerialPort]::GetPortNames()
  $ports=@($ports | Where-Object { $online -contains $_ })
  if(!$ports.Count){throw '未找到可用的 CH340。检查 Type-C 数据线、USB 接口和设备管理器中的 CH340 驱动。'}
  Write-Host "CH340: $ports"
  if($ports.Count -eq 1){return $ports[0]}
  $pick=(Read-Host '有多个设备，请输入主板端口，例如 COM5').Trim().ToUpper()
  if($ports -notcontains $pick){throw '串口不在检测列表中，已取消。'}
  return $pick
}
try {
  $port=Find-CH340
  $uart=[IO.Ports.SerialPort]::new($port,115200,'Even',8,'One')
  $uart.ReadTimeout=500
  $uart.WriteTimeout=500
  $uart.Open()
  Write-Host "已打开 $port 115200 8E1。仅检测同步应答，不会写入。"
  if($env:UART_MODE -ne '--once'){
    Write-Host '先架空车轮。设 BOOT0=1、BOOT1(PB2)=0，按下并松开 RESET，然后按回车。'
    [void](Read-Host '准备好后按回车')
  }
  $uart.DiscardInBuffer()
  Start-Sleep -Milliseconds 300
  if($uart.BytesToRead){
    Write-Host '同步前已收到数据，可能仍运行应用程序或有其他设备占线。请检查启动电平。'
    exit 2
  }
  $uart.Write([byte[]]@(0x7F),0,1)
  try {$b=$uart.ReadByte()} catch [TimeoutException] {
    Write-Host '未收到应答。请确认复位时 BOOT0 高、PB2 低，检查 CH340 TXD 到 PB11 及 PB10 到 RXD 的通路。'
    exit 3
  }
  Write-Host ('收到 0x{0:X2}' -f $b)
  if($b -eq 0x79){
    Write-Host '握手成功。关闭此窗口，运行 flash_uart.bat，在提示时再按一次 RESET，然后输入 Y。' -ForegroundColor Green
    exit 0
  }
  Write-Host '未收到预期的 0x79。若为 0x1F 请重新复位；若为 0x7F 请检查 TX/RX 是否短接回环。'
  exit 4
} catch {
  Write-Host $_.Exception.Message -ForegroundColor Red
  exit 1
} finally {
  if($uart){$uart.Dispose()}
}

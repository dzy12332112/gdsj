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
function Check-Hex($file) {
  $base=0; $first=$null; $eof=$false
  foreach($line in [IO.File]::ReadLines($file)){
    if(!$line.Trim()){continue}
    if($eof -or $line -notmatch '^:[0-9a-f]{10,}$'){throw 'HEX 文件格式异常'}
    $n=[Convert]::ToInt32($line.Substring(1,2),16)
    if($line.Length -ne 11+2*$n){throw 'HEX 记录长度异常'}
    $sum=0
    for($i=1;$i -lt $line.Length;$i+=2){$sum+=[Convert]::ToInt32($line.Substring($i,2),16)}
    if(($sum -band 255) -ne 0){throw 'HEX 校验和错误'}
    $addr=[Convert]::ToInt32($line.Substring(3,4),16)
    switch($line.Substring(7,2)){
      '04' {$base=[int64][Convert]::ToInt32($line.Substring(9,4),16)*65536}
      '00' {
        $a=$base+$addr
        if($null -eq $first){$first=$a}
        if($a -lt 0x08000000 -or $a+$n -gt 0x08080000){throw '数据超出 STM32F407VE 512KB Flash 范围'}
      }
      '01' {$eof=$true}
      '05' {}
      default {throw '不支持的 HEX 记录'}
    }
  }
  if(!$eof -or $first -ne 0x08000000){throw 'HEX 不完整或起始地址不是 0x08000000'}
}
try {
  $root=(Get-Location).Path
  $uv="$env:LOCALAPPDATA\Keil_v5\UV4\UV4.exe"
  $cli="$env:LOCALAPPDATA\Programs\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
  $mdk="$root\MDK-ARM"
  $hex="$mdk\guangdiansheji\guangdiansheji.hex"
  $log="$mdk\uart_build.log"
  foreach($f in @($uv,$cli,"$mdk\guangdiansheji.uvprojx")){
    if(!(Test-Path -LiteralPath $f)){throw "找不到 $f"}
  }
  Write-Host '[1/3] Keil 全量编译，请稍候...'
  $begin=Get-Date
  $proc=Start-Process -FilePath $uv -WorkingDirectory $mdk -ArgumentList '-r guangdiansheji.uvprojx -t guangdiansheji -o uart_build.log' -WindowStyle Hidden -PassThru -Wait
  $lines=Get-Content -LiteralPath $log
  $lines | Select-Object -Last 6 | Out-Host
  if($proc.ExitCode -notin 0,1 -or !($lines -match '\b0 Error\(s\)') -or (Get-Item $log).LastWriteTime -lt $begin -or (Get-Item $hex).LastWriteTime -lt $begin){throw "编译失败或没有生成新 HEX，禁止烧录。查看 $log"}
  Check-Hex $hex
  Write-Host "[2/3] $hex  起始 0x08000000"
  $port=Find-CH340
  if($env:UART_MODE -eq '--check'){Write-Host '仅检查，未写入。';exit 0}
  Write-Host '架空车轮，主板独立供电，关闭串口助手。设置 BOOT0=1、BOOT1=0 后按 RESET。' -ForegroundColor Yellow
  if((Read-Host "确认 $port 对应本板且已复位？输入 Y 覆盖应用程序，其他键取消") -ne 'Y'){throw '已取消，未写入。'}
  if([IO.Ports.SerialPort]::GetPortNames() -notcontains $port) {throw "$port 已掉线，重新插入 Type-C 数据线并复位。"}
  if((Find-CH340) -ne $port){throw '端口变化，已取消。'}
  Write-Host "[3/3] USART3 $port 115200 8E1，写入并校验..."
  # HEX 自带地址；不执行全片擦除、解锁、跳转或复位。
  & $cli -c "port=$port" br=115200 P=EVEN db=8 sb=1 fc=OFF -w $hex -v | Tee-Object -FilePath "$mdk\uart_flash.log" | Out-Host
  $code=$LASTEXITCODE
  if([IO.Ports.SerialPort]::GetPortNames() -notcontains $port -and $code -ne 0){throw "$port 已从 Windows 消失，请检查 USB 线和主板供电，重新连接后复位。"}
  if($code -ne 0){throw "CubeProgrammer 返回 $code。请看上方原始错误和 MDK-ARM\uart_flash.log"}
  $result=Get-Content "$mdk\uart_flash.log" -Raw
  if(!$result -or $result -notmatch 'verified successfully|verification successful|verification.*success|verify.*success' -or $result -match 'Error:'){throw '未确认校验成功，请检查 uart_flash.log，暂勿启动。'}
  Write-Host '写入和校验成功。请恢复 BOOT0=0，保持车轮架空，按 RESET 运行。full1 默认上电静止，请确认无外部运动指令并核对 fw=full1。' -ForegroundColor Green
  exit 0
} catch {
  Write-Host $_.Exception.Message -ForegroundColor Red
  Write-Host '无法打开 COM：关闭串口助手、其他烧录工具和占用此口的 ROS 节点。'
  Write-Host '超时/无应答：检查供电和共地，CH340 TXD 接 PB11，RXD 接 PB10。确保 BOOT0=1、BOOT1=0，重新复位。'
  Write-Host '移除其他 Bootloader 接口上的通信干扰。写入/校验报错时保持引导模式，检查供电及写保护后重试，不要启动不完整程序。'
  exit 1
}

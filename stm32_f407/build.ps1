param([switch]$ImuRtos)
$ErrorActionPreference='Stop'
Set-Location $PSScriptRoot
$gcc=(Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue).Source
if(!$gcc){$gcc=(Get-ChildItem 'C:/ST/*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe'|Select-Object -First 1).FullName}
if(!$gcc){throw 'ARM GCC not found'}
$bin=Split-Path $gcc
New-Item build -ItemType Directory -Force|Out-Null
$hal='Drivers/STM32F4xx_HAL_Driver'
$cmsis='Drivers/CMSIS'
$dev="$cmsis/Device/ST/STM32F4xx"
$src=@(Get-ChildItem Core/Src/*.c|ForEach-Object {"Core/Src/"+$_.Name})
$src+=@('hal','hal_adc','hal_adc_ex','hal_cortex','hal_dma','hal_dma_ex','hal_flash','hal_flash_ex','hal_gpio','hal_i2c','hal_i2c_ex','hal_pwr','hal_pwr_ex','hal_rcc','hal_rcc_ex','hal_tim','hal_tim_ex','hal_uart'|ForEach-Object {"$hal/Src/stm32f4xx_$_.c"})
$out='build/car'
$extra=@()
if($ImuRtos){
 $out='build/car_imu_rtos'
 $kernel='Middlewares/FreeRTOS'
 $port="$kernel/portable/GCC/ARM_CM4F"
 $extra=@('-DIMU_FREERTOS=1','-IRTOS',"-I$kernel/include","-I$port")
 $src+=@('RTOS/imu_rtos.c','RTOS/imu_i2c.c',"$kernel/tasks.c","$kernel/queue.c","$kernel/list.c","$port/port.c")
}
& $gcc -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=gnu11 -Os -Wall -Wextra -Wno-unused-parameter -ffunction-sections -fdata-sections -DSTM32F407xx -DUSE_HAL_DRIVER -ICore/Inc "-I$hal/Inc" "-I$cmsis/Include" "-I$dev/Include" @extra @src 'GCC/syscalls.c' 'GCC/sysmem.c' "$dev/Source/Templates/gcc/startup_stm32f407xx.s" '-TSTM32F407VETX_FLASH.ld' --specs=nano.specs --specs=nosys.specs -u _printf_float "-Wl,--gc-sections,-Map=$out.map" -lm -o "$out.elf"
if($LASTEXITCODE){throw 'Build failed'}
& "$bin/arm-none-eabi-objcopy.exe" -O ihex "$out.elf" "$out.hex"
if($LASTEXITCODE){throw 'HEX failed'}
& "$bin/arm-none-eabi-size.exe" "$out.elf"



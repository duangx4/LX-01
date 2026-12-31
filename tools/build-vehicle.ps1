[CmdletBinding()]
param([switch]$Clean, [ValidateSet('vehicle','lx01','m7_uart','m7_can2')][string]$Project = 'vehicle')
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$ide = $env:STM32CUBEIDE_DIR
if (!$ide) { throw 'Set STM32CUBEIDE_DIR to the STM32CubeIDE directory containing plugins.' }
$gcc = Get-ChildItem -LiteralPath (Join-Path $ide 'plugins') -Filter arm-none-eabi-gcc.exe -Recurse | Select-Object -First 1 -ExpandProperty FullName
if (!$gcc) { throw 'CubeIDE bundled ARM GCC not found.' }
$bin = Split-Path $gcc
$diagProject = Join-Path $root 'firmware/vehicle'
$base = Join-Path $root 'firmware/f405_smoke'
$image = if ($Project -eq 'lx01') { 'lx01_chassis' } elseif ($Project -eq 'vehicle') { 'vehicle_can_diag' } else { $Project }
$out = Join-Path $root ".local/$Project-gcc"
New-Item -ItemType Directory -Force -Path $out,(Join-Path $root 'logs') | Out-Null
$log = Join-Path $root ("logs/$Project-build-" + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.log')
$common = @('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Os','-g3','-ffunction-sections','-fdata-sections','-Wall','-Wextra','-Werror','-DUSE_HAL_DRIVER','-DSTM32F405xx','-DHSE_VALUE=8000000U')
# The released ELF can be debugged and reproduced from the extracted source tree.
$common += "-ffile-prefix-map=$root=."
$common += '-I' + (Join-Path $diagProject 'Inc')
foreach ($inc in @('Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/STM32F4xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Include','Drivers/CMSIS/Device/ST/STM32F4xx/Include')) {
    $common += '-I' + (Join-Path $base $inc)
}
# Reuse the existing ST HAL/CMSIS in place, retaining its license. No vendor motor code is copied.
$units = @('bridge_rx', 'bridge_wire', 'vehicle_drive_mix', 'vehicle_drive_pipeline',
           'vehicle_motion_safety', 'vehicle_zdt_adapter', 'vehicle_zdt_frame', 'diag_board', 'diag_syscalls')
if ($Project -eq 'm7_uart') {
    $units = @('m7_uart', 'diag_syscalls')
} elseif ($Project -eq 'm7_can2') {
    $units = @('m7_can2', 'diag_board', 'diag_syscalls')
} elseif ($Project -eq 'lx01') {
    $units += @('vehicle_chassis', 'chassis_main', 'diag_protocol', 'wheel_feedback')
} else {
    $units += @('can_diag', 'diag_protocol')
}
$sources = @($units | ForEach-Object { Join-Path $diagProject "Src/$_.c" })
foreach ($unit in @('hal','hal_can','hal_cortex','hal_dma','hal_flash','hal_flash_ex','hal_gpio','hal_pwr','hal_pwr_ex','hal_rcc','hal_rcc_ex','hal_uart')) {
    $sources += Join-Path $base ('Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_' + $unit + '.c')
}
$sources += Join-Path $base 'Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/system_stm32f4xx.c'
$sources += Join-Path $base 'Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f405xx.s'
$objects = @()
"Compiler: $gcc`nAlways rebuilding all sources; no object cache reuse." | Tee-Object -FilePath $log
foreach ($source in $sources) {
    $obj = Join-Path $out (([IO.Path]::GetFileName($source)) + '.o')
    $unitFlags = @()
    # ST HAL 1.28.0 has intentionally unused parameters for single-bank F405.
    # Keep warnings fatal for our application; do not modify the ST library.
    if ($source.StartsWith((Join-Path $base 'Drivers'), [StringComparison]::OrdinalIgnoreCase)) {
        $unitFlags += '-Wno-unused-parameter'
    }
    & $gcc @common @unitFlags -std=gnu11 -c $source -o $obj 2>&1 | Tee-Object -FilePath $log -Append
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $source. See $log" }
    $objects += $obj
}
$elf = Join-Path $out "$image.elf"
$linker = Join-Path $base 'STM32CubeIDE/STM32F405RGTX_FLASH.ld'
$linkArgs = $common + $objects + @('-T',$linker,'--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections',('-Wl,-Map=' + (Join-Path $out "$image.map")),'-o',$elf)
& $gcc @linkArgs 2>&1 | Tee-Object -FilePath $log -Append
if ($LASTEXITCODE -ne 0) { throw "Link failed. See $log" }
foreach ($format in @(@('ihex','hex'),@('binary','bin'))) {
    & (Join-Path $bin 'arm-none-eabi-objcopy.exe') -O $format[0] $elf (Join-Path $out ($image + '.' + $format[1]))
    if ($LASTEXITCODE -ne 0) { throw 'objcopy failed' }
}
& (Join-Path $bin 'arm-none-eabi-size.exe') $elf | Tee-Object -FilePath $log -Append
if ($LASTEXITCODE -ne 0) { throw 'size failed' }
Get-FileHash -Algorithm SHA256 -LiteralPath $elf,(Join-Path $out "$image.bin") | Format-List | Out-String | Tee-Object -FilePath $log -Append
Write-Host "ELF: $elf"
Write-Host "Log: $log"

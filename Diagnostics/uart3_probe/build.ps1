param(
    [string]$Toolchain = 'D:\keil5\ARM\ARMCLANG\bin',
    [string]$OutputDirectory = 'D:\Codex\build\uart3-direct-test'
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$outputRoot = [IO.Path]::GetFullPath($OutputDirectory)
if (-not $outputRoot.StartsWith('D:\Codex\', [StringComparison]::OrdinalIgnoreCase)) {
    throw 'Build output must stay under D:\Codex.'
}
$null = New-Item -ItemType Directory -Path $outputRoot -Force
$compiler = Join-Path $Toolchain 'armclang.exe'
$assembler = Join-Path $Toolchain 'armasm.exe'
$linker = Join-Path $Toolchain 'armlink.exe'
$converter = Join-Path $Toolchain 'fromelf.exe'
$options = @('--target=arm-arm-none-eabi', '-mcpu=cortex-m4',
    '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard', '-std=c99', '-Oz',
    '-Wall', '-Wextra', '-Werror=implicit-function-declaration',
    '-DUSE_HAL_DRIVER', '-DSTM32F407xx', '-DHSE_VALUE=8000000U')
foreach ($include in @('Core/Inc', 'Drivers/STM32F4xx_HAL_Driver/Inc',
    'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy', 'Drivers/CMSIS/Include',
    'Drivers/CMSIS/Device/ST/STM32F4xx/Include')) {
    $options += '-I' + (Join-Path $repo $include)
}
$objects = @()
$sources = @('Core/Src/system_stm32f4xx.c')
foreach ($driver in @('hal', 'hal_cortex', 'hal_rcc', 'hal_rcc_ex',
    'hal_gpio', 'hal_uart', 'hal_dma', 'hal_pwr', 'hal_flash', 'hal_flash_ex')) {
    $sources += 'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_' + $driver + '.c'
}
foreach ($source in $sources) {
    $obj = Join-Path $outputRoot ([IO.Path]::GetFileNameWithoutExtension($source) + '.o')
    & $compiler @options -c (Join-Path $repo $source) -o $obj
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $source" }
    $objects += $obj
}
$startup = Join-Path $outputRoot 'startup_stm32f407xx.o'
& $assembler --cpu Cortex-M4 --fpu FPv4-SP -o $startup (Join-Path $repo 'MDK-ARM/startup_stm32f407xx.s')
if ($LASTEXITCODE -ne 0) { throw 'Startup assembly failed.' }
$objects += $startup
$scatter = Join-Path $outputRoot 'uart3_probe.sct'
@'
LR_IROM1 0x08000000 0x00080000 {
  ER_IROM1 0x08000000 0x00080000 {
    startup_stm32f407xx.o (RESET, +First)
    *(InRoot$$Sections)
    .ANY (+RO)
    .ANY (+XO)
  }
  RW_IRAM1 0x20000000 0x00020000 {
    .ANY (+RW +ZI)
  }
}
'@ | Set-Content -LiteralPath $scatter -Encoding Ascii
foreach ($clock in @('HSE', 'HSI')) {
    $useHsi = if ($clock -eq 'HSI') { 1 } else { 0 }
    $mainObject = Join-Path $outputRoot ('probe_' + $clock + '.o')
    & $compiler @options "-DUART3_PROBE_USE_HSI=$useHsi" -c (Join-Path $PSScriptRoot 'main.c') -o $mainObject
    if ($LASTEXITCODE -ne 0) { throw "Probe compile failed: $clock" }
    $target = Join-Path $outputRoot ('UART3_' + $clock + '_NO_RTOS')
    & $linker --cpu=Cortex-M4.fp.sp --scatter $scatter --map --info=sizes --list "$target.map" --output "$target.axf" @objects $mainObject
    if ($LASTEXITCODE -ne 0) { throw "Link failed: $clock" }
    & $converter --i32combined --output "$target.hex" "$target.axf"
    if ($LASTEXITCODE -ne 0) { throw "HEX export failed: $clock" }
    Write-Output "Built $target.hex"
}

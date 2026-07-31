[CmdletBinding()]
param(
    [string]$CubeIdeRoot = 'C:\ST\STM32CubeIDE_1.17.0\STM32CubeIDE',
    [ValidateSet('Debug', 'Release')]
    [string]$Configuration = 'Release',
    [ValidateSet('ArmController', 'DualMotorSmokeTest')]
    [string]$FirmwareVariant = 'ArmController'
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$variantDirectory = if ($FirmwareVariant -eq 'ArmController') {
    Join-Path 'build\cubeide' $Configuration
}
else {
    Join-Path (Join-Path 'build\cubeide' $Configuration) $FirmwareVariant
}
$buildDir = Join-Path $repoRoot $variantDirectory
$toolPluginRoot = Join-Path $CubeIdeRoot 'plugins'

function Find-CubeTool {
    param([Parameter(Mandatory)][string]$Name)
    $tool = Get-ChildItem -LiteralPath $toolPluginRoot -Filter $Name -File -Recurse -ErrorAction SilentlyContinue |
        Select-Object -First 1
    if ($null -eq $tool) {
        throw "CubeIDE tool not found: $Name under $toolPluginRoot"
    }
    return $tool.FullName
}

$gcc = Find-CubeTool 'arm-none-eabi-gcc.exe'
$objcopy = Find-CubeTool 'arm-none-eabi-objcopy.exe'
$size = Find-CubeTool 'arm-none-eabi-size.exe'

New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
Get-ChildItem -LiteralPath $buildDir -File -ErrorAction SilentlyContinue | Remove-Item -Force

$includeArguments = @(
    'firmware\App\Inc',
    'firmware\BSP\Inc',
    'firmware\Core\Inc',
    'firmware\CMSIS',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\inc'
) | ForEach-Object { '-I' + (Join-Path $repoRoot $_) }

$sources = @(
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\App\Src') -File -Filter '*.c'
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\BSP\Src') -File -Filter '*.c'
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\Core\Src') -File -Filter '*.c'
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\misc.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_dma.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_can.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_flash.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_gpio.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_rcc.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_tim.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_usart.c')
    Get-Item -LiteralPath (Join-Path $repoRoot 'firmware\STM32CubeIDE\startup_stm32f103xb.s')
)

$optimization = if ($Configuration -eq 'Debug') { '-Og' } else { '-Os' }
$commonArguments = @(
    '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft',
    '-DSTM32F10X_MD', '-DUSE_STDPERIPH_DRIVER',
    '-ffunction-sections', '-fdata-sections', '-fno-common',
    '-Wall', '-Wextra', $optimization, '-g3'
)
$variantArguments = if ($FirmwareVariant -eq 'DualMotorSmokeTest') {
    @('-DARM_DUAL_MOTOR_SMOKE_TEST')
}
else {
    @()
}
$objects = @()

foreach ($source in $sources) {
    $relative = $source.FullName.Substring($repoRoot.Length + 1) -replace '[:\\/]', '_'
    $object = Join-Path $buildDir ($relative + '.o')
    $arguments = @($commonArguments) + $variantArguments
    if ($source.Extension -eq '.c') {
        $arguments += @('-std=c11') + $includeArguments
    }
    $arguments += @('-c', $source.FullName, '-o', $object)
    & $gcc @arguments
    if ($LASTEXITCODE -ne 0) {
        throw "CubeIDE GCC compile failed: $($source.FullName)"
    }
    $objects += $object
}

$elf = Join-Path $buildDir ($FirmwareVariant + '.elf')
$map = Join-Path $buildDir ($FirmwareVariant + '.map')
$hex = Join-Path $buildDir ($FirmwareVariant + '.hex')
$bin = Join-Path $buildDir ($FirmwareVariant + '.bin')
$linkerScript = Join-Path $repoRoot 'firmware\STM32CubeIDE\STM32F103C8TX_FLASH.ld'
$linkArguments = @(
    '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft',
    '-T', $linkerScript,
    '--specs=nosys.specs', '--specs=nano.specs',
    '-Wl,--gc-sections', ('-Wl,-Map=' + $map), '-Wl,--print-memory-usage',
    '-Wl,-u,_printf_float'
) + $objects + @('-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group', '-o', $elf)

& $gcc @linkArguments
if ($LASTEXITCODE -ne 0) {
    throw 'CubeIDE GCC link failed.'
}

& $objcopy -O ihex $elf $hex
if ($LASTEXITCODE -ne 0) { throw 'HEX generation failed.' }
& $objcopy -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { throw 'BIN generation failed.' }
& $size $elf
if ($LASTEXITCODE -ne 0) { throw 'Size reporting failed.' }

Write-Host "ELF=$elf"
Write-Host "HEX=$hex"
Write-Host "BIN=$bin"

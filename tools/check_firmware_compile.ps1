[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$compiler = 'E:\arm-gnu-toolchain-15.2.rel1-mingw-w64-i686-arm-none-eabi\bin\arm-none-eabi-gcc.exe'
$buildDir = Join-Path $repoRoot 'build\arm-check'

if (-not (Test-Path -LiteralPath $compiler -PathType Leaf)) {
    throw "ARM compiler not found: $compiler"
}
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null

$includeArguments = @(
    'firmware\App\Inc',
    'firmware\BSP\Inc',
    'firmware\Core\Inc',
    'firmware\CMSIS',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\inc'
) | ForEach-Object { '-I' + (Join-Path $repoRoot $_) }

$projectSources = @(
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\App\Src') -File -Filter '*.c'
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\BSP\Src') -File -Filter '*.c'
    Get-ChildItem -LiteralPath (Join-Path $repoRoot 'firmware\Core\Src') -File -Filter '*.c'
)
$supportSources = @(
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\misc.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_dma.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_exti.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_gpio.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_rcc.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_tim.c',
    'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_usart.c'
) | ForEach-Object { Get-Item -LiteralPath (Join-Path $repoRoot $_) }

foreach ($source in @($projectSources) + @($supportSources)) {
    $relative = $source.FullName.Substring($repoRoot.Length + 1) -replace '[:\\/]', '_'
    $object = Join-Path $buildDir ($relative + '.o')
    & $compiler -mcpu=cortex-m3 -mthumb -std=c11 -Wall -Wextra `
        -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER @includeArguments `
        -c $source.FullName -o $object
    if ($LASTEXITCODE -ne 0) {
        throw "ARM compile failed: $($source.FullName)"
    }
}

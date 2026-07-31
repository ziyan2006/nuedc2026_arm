[CmdletBinding()]
param(
    [string]$CubeIdeRoot = 'C:\ST\STM32CubeIDE_1.17.0\STM32CubeIDE',
    [ValidateSet('Debug', 'Release')]
    [string]$Configuration = 'Release'
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot

& (Join-Path $PSScriptRoot 'build_cubeide.ps1') -CubeIdeRoot $CubeIdeRoot `
    -Configuration $Configuration -FirmwareVariant DualMotorSmokeTest
if ($LASTEXITCODE -ne 0) {
    throw 'Dual motor smoke-test build failed.'
}

$firmwareHex = Join-Path $repoRoot (
    'build\cubeide\' + $Configuration + '\DualMotorSmokeTest\DualMotorSmokeTest.hex')
& (Join-Path $PSScriptRoot 'flash_stlink.ps1') -CubeIdeRoot $CubeIdeRoot `
    -FirmwareHex $firmwareHex
if ($LASTEXITCODE -ne 0) {
    throw 'Dual motor smoke-test programming failed.'
}

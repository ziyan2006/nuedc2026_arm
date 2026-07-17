[CmdletBinding()]
param(
    [string]$CubeIdeRoot = 'C:\ST\STM32CubeIDE_1.17.0\STM32CubeIDE',
    [string]$FirmwareHex = '',
    [switch]$SkipProbeList
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($FirmwareHex)) {
    $FirmwareHex = Join-Path $repoRoot 'build\cubeide\Release\ArmController.hex'
}
$FirmwareHex = (Resolve-Path -LiteralPath $FirmwareHex).Path
$programmer = Get-ChildItem -LiteralPath (Join-Path $CubeIdeRoot 'plugins') `
    -Filter 'STM32_Programmer_CLI.exe' -File -Recurse -ErrorAction SilentlyContinue |
    Select-Object -First 1
if ($null -eq $programmer) {
    throw "STM32 Programmer CLI not found under $CubeIdeRoot"
}

if (-not $SkipProbeList) {
    & $programmer.FullName -l
    if ($LASTEXITCODE -ne 0) {
        throw 'ST-Link probe listing failed.'
    }
}

& $programmer.FullName -c port=SWD -w $FirmwareHex -v -rst
if ($LASTEXITCODE -ne 0) {
    throw 'Firmware programming failed.'
}

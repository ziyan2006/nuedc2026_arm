[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$mainPath = Join-Path $repoRoot 'firmware\Core\Src\main.c'
$source = Get-Content -LiteralPath $mainPath -Raw
$match = [regex]::Match($source, 'static bool rmds_motor_enable\(void \*context\)(?<body>.*?)static bool rmds_motor_disable', [System.Text.RegularExpressions.RegexOptions]::Singleline)
if (-not $match.Success) { throw 'rmds_motor_enable() not found' }
$body = $match.Groups['body'].Value
$offIndex = $body.IndexOf('RMDS_COMMAND_MOTOR_OFF', [System.StringComparison]::Ordinal)
$accelerationIndex = $body.IndexOf('rmds_build_acceleration_write', [System.StringComparison]::Ordinal)
$positionIndex = $body.IndexOf('rmds_build_single_turn_position', [System.StringComparison]::Ordinal)
$runIndex = $body.IndexOf('RMDS_COMMAND_MOTOR_RUN', [System.StringComparison]::Ordinal)
if ($offIndex -ge 0) { throw 'RMD enable must not use MOTOR_OFF because it clears the saved control mode' }
if ($accelerationIndex -ge 0) { throw 'RMD enable must not overwrite the unverified motor acceleration parameter' }
if ($positionIndex -lt 0 -or $runIndex -lt 0 -or $runIndex -ge $positionIndex) { throw 'RMD enable must restore MOTOR_RUN before issuing a current-angle hold' }
if ($body -notmatch 'motor->feedback_request_count\s*=\s*0u') { throw 'RMD enable must reset feedback scheduling' }

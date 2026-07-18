[CmdletBinding(DefaultParameterSetName = 'Command')]
param(
    [Parameter(ParameterSetName = 'Command', Mandatory = $true)]
    [string]$Command,
    [Parameter(ParameterSetName = 'State', Mandatory = $true)]
    [switch]$State,
    [Parameter(ParameterSetName = 'Events', Mandatory = $true)]
    [switch]$Events,
    [int]$After = 0,
    [ValidateRange(0, 30)]
    [int]$WaitSeconds = 2,
    [string]$SessionPath
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($SessionPath)) {
    $SessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
}
$SessionPath = [IO.Path]::GetFullPath($SessionPath)

if (-not (Test-Path -LiteralPath $SessionPath -PathType Leaf)) {
    throw "Arm debug session not found: $SessionPath. Start tools\start_arm_ui.ps1 first."
}

try {
    $session = Get-Content -LiteralPath $SessionPath -Raw | ConvertFrom-Json
}
catch {
    throw "Arm debug session is invalid: $SessionPath. $($_.Exception.Message)"
}

if ([string]::IsNullOrWhiteSpace([string]$session.baseUrl) -or
    [string]::IsNullOrWhiteSpace([string]$session.token)) {
    throw "Arm debug session is missing baseUrl or token: $SessionPath"
}

$baseUrl = ([string]$session.baseUrl).TrimEnd('/')
$headers = @{ 'X-Arm-Debug-Token' = [string]$session.token }

function Invoke-ArmDebugRequest {
    param(
        [Parameter(Mandatory = $true)][string]$Path,
        [ValidateSet('GET', 'POST')][string]$Method = 'GET',
        $Body
    )

    $parameters = @{
        Uri = "$baseUrl$Path"
        Method = $Method
        Headers = $headers
        ErrorAction = 'Stop'
    }
    if ($PSBoundParameters.ContainsKey('Body')) {
        $parameters.ContentType = 'application/json'
        $parameters.Body = $Body | ConvertTo-Json -Depth 8 -Compress
    }
    try {
        return Invoke-RestMethod @parameters
    }
    catch {
        throw "Arm debug request failed: $Method $Path. $($_.Exception.Message)"
    }
}

function Write-ArmDebugJson {
    param($Value)
    $Value | ConvertTo-Json -Depth 10
}

if ($State) {
    Write-ArmDebugJson (Invoke-ArmDebugRequest -Path '/__debug/state')
    exit 0
}

if ($Events) {
    if ($After -lt 0) {
        throw '-After must be zero or greater.'
    }
    Write-ArmDebugJson (Invoke-ArmDebugRequest -Path "/__debug/events?after=$After")
    exit 0
}

$trimmedCommand = $Command.Trim()
if ([string]::IsNullOrWhiteSpace($trimmedCommand) -or
    $trimmedCommand.Length -gt 95 -or
    $trimmedCommand.Contains("`r") -or $trimmedCommand.Contains("`n")) {
    throw 'Command must be a single non-empty line no longer than 95 characters.'
}

$stateSnapshot = Invoke-ArmDebugRequest -Path '/__debug/state'
if (-not $stateSnapshot.pageOnline) {
    throw 'Arm debug page is offline. Open the UI and wait for its heartbeat.'
}
if (-not $stateSnapshot.serialConnected) {
    throw 'Arm debug page is online but the serial port is not connected.'
}

$queued = Invoke-ArmDebugRequest -Path '/__debug/command' -Method POST -Body @{
    command = $trimmedCommand
}
$collected = [Collections.ArrayList]::new()
$afterSequence = [long]$queued.eventSequence
$deadline = [DateTimeOffset]::UtcNow.AddSeconds($WaitSeconds)
$quietUntil = $null

while ($WaitSeconds -gt 0 -and [DateTimeOffset]::UtcNow -lt $deadline) {
    $batch = Invoke-ArmDebugRequest -Path "/__debug/events?after=$afterSequence"
    $newEvents = @($batch.events)
    if ($newEvents.Count -gt 0) {
        foreach ($eventItem in $newEvents) {
            [void]$collected.Add($eventItem)
        }
        $afterSequence = [long]$batch.lastSequence
        $quietUntil = [DateTimeOffset]::UtcNow.AddMilliseconds(300)
    }
    elseif ($null -ne $quietUntil -and [DateTimeOffset]::UtcNow -ge $quietUntil) {
        break
    }
    Start-Sleep -Milliseconds 100
}

Write-ArmDebugJson ([pscustomobject]@{
    submitted = $queued
    events = @($collected)
})

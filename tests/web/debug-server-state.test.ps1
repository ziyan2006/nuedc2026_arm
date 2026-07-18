$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
Import-Module (Join-Path $repoRoot 'tools\arm_debug_server.psm1') -Force

function Assert-Equal($Expected, $Actual, [string]$Message) {
    if ($Expected -ne $Actual) {
        throw "$Message. Expected=$Expected Actual=$Actual"
    }
}

$now = [DateTimeOffset]::Parse('2026-07-18T12:00:00Z')
$state = New-ArmDebugState -Token 'test-token' -Now $now
$queued = Add-ArmDebugCommand -State $state -Command 'STATUS' -Now $now
Assert-Equal 'cmd-000001' $queued.id 'First command id'
Assert-Equal 1 $state.Commands.Count 'Queued command count'

[void](Update-ArmDebugHeartbeat -State $state -ClientId 'page-a' `
    -SerialConnected $true -ControllerState 'DISABLED' -Fault 0 -Now $now)
$taken = Take-ArmDebugCommand -State $state -ClientId 'page-a' -Now $now
Assert-Equal 'STATUS' $taken.command 'FIFO command'

$event = Add-ArmDebugEvent -State $state -Type 'serial-line' `
    -Payload @{ line = 'STATUS DISABLED FAULT=0' } -Now $now
Assert-Equal 1 $event.sequence 'First event sequence'
Assert-Equal 1 (Get-ArmDebugEvents -State $state -After 0).Count 'Event count'

Add-ArmDebugCommand -State $state -Command 'HELP' -Now $now | Out-Null
[void](Remove-ExpiredArmDebugCommands -State $state -Now $now.AddSeconds(31))
Assert-Equal 0 $state.Commands.Count 'Expired command removal'

$snapshot = Get-ArmDebugSnapshot -State $state -Now $now.AddSeconds(4)
Assert-Equal $false $snapshot.pageOnline 'Stale page heartbeat'

$multiPageState = New-ArmDebugState -Token 'test-token' -Now $now
[void](Add-ArmDebugCommand -State $multiPageState -Command 'STATUS' -Now $now)
[void](Update-ArmDebugHeartbeat -State $multiPageState -ClientId 'connected-page' `
    -SerialConnected $true -ControllerState 'DISABLED' -Fault 0 -Now $now)
[void](Update-ArmDebugHeartbeat -State $multiPageState -ClientId 'newer-disconnected-page' `
    -SerialConnected $false -ControllerState 'UNKNOWN' -Fault 0 -Now $now.AddSeconds(1))
$multiPageCommand = Take-ArmDebugCommand -State $multiPageState `
    -ClientId 'connected-page' -Now $now.AddSeconds(1)
Assert-Equal 'STATUS' $multiPageCommand.command 'Connected page remains eligible'

Assert-Equal 64 (New-ArmDebugToken).Length 'Token length'

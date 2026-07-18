Set-StrictMode -Version Latest

$script:ArmDebugHeartbeatTimeoutSeconds = 3
$script:ArmDebugCommandTimeoutSeconds = 30
$script:ArmDebugEventLimit = 200

function New-ArmDebugState {
    param(
        [Parameter(Mandatory = $true)][string]$Token,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    [pscustomobject]@{
        Token = $Token
        Commands = [Collections.ArrayList]::new()
        Events = [Collections.ArrayList]::new()
        Clients = @{}
        NextCommandId = 1
        NextEventSequence = 1
        CreatedAt = $Now
    }
}

function Add-ArmDebugCommand {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][string]$Command,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    $item = [pscustomobject]@{
        id = 'cmd-{0:D6}' -f $State.NextCommandId
        command = $Command.Trim()
        queuedAt = $Now
        expiresAt = $Now.AddSeconds($script:ArmDebugCommandTimeoutSeconds)
    }
    $State.NextCommandId++
    [void]$State.Commands.Add($item)
    return $item
}

function Update-ArmDebugHeartbeat {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][string]$ClientId,
        [Parameter(Mandatory = $true)][bool]$SerialConnected,
        [string]$ControllerState,
        [int]$Fault = 0,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    $client = [pscustomobject]@{
        clientId = $ClientId
        serialConnected = $SerialConnected
        controllerState = if ([string]::IsNullOrWhiteSpace($ControllerState)) { 'UNKNOWN' } else { $ControllerState }
        fault = $Fault
        lastHeartbeatAt = $Now
    }
    $State.Clients[$ClientId] = $client
    return $client
}

function Get-ArmDebugActiveClient {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    $active = @($State.Clients.Values | Where-Object {
        ($Now - $_.lastHeartbeatAt).TotalSeconds -le $script:ArmDebugHeartbeatTimeoutSeconds
    } | Sort-Object `
        @{ Expression = 'serialConnected'; Descending = $true },
        @{ Expression = 'lastHeartbeatAt'; Descending = $true })
    if ($active.Count -eq 0) {
        return $null
    }
    return $active[0]
}

function Remove-ExpiredArmDebugCommands {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    $expired = @($State.Commands | Where-Object { $_.expiresAt -le $Now })
    foreach ($item in $expired) {
        [void]$State.Commands.Remove($item)
        [void](Add-ArmDebugEvent -State $State -Type 'command-expired' -Payload @{
            commandId = $item.id
            command = $item.command
        } -Now $Now)
    }
    return $expired.Count
}

function Take-ArmDebugCommand {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][string]$ClientId,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    Remove-ExpiredArmDebugCommands -State $State -Now $Now | Out-Null
    if (-not $State.Clients.ContainsKey($ClientId)) {
        return $null
    }
    $client = $State.Clients[$ClientId]
    if (($Now - $client.lastHeartbeatAt).TotalSeconds -gt $script:ArmDebugHeartbeatTimeoutSeconds -or
        -not $client.serialConnected) {
        return $null
    }
    if ($State.Commands.Count -eq 0) {
        return $null
    }
    $item = $State.Commands[0]
    [void]$State.Commands.RemoveAt(0)
    return $item
}

function Add-ArmDebugEvent {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][string]$Type,
        [hashtable]$Payload = @{},
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    $event = [ordered]@{
        sequence = $State.NextEventSequence
        type = $Type
        timestamp = $Now
    }
    $State.NextEventSequence++
    foreach ($key in $Payload.Keys) {
        if ($key -notin @('sequence', 'type', 'timestamp')) {
            $event[$key] = $Payload[$key]
        }
    }
    $eventObject = [pscustomobject]$event
    [void]$State.Events.Add($eventObject)
    while ($State.Events.Count -gt $script:ArmDebugEventLimit) {
        [void]$State.Events.RemoveAt(0)
    }
    return $eventObject
}

function Get-ArmDebugEvents {
    param(
        [Parameter(Mandatory = $true)]$State,
        [long]$After = 0
    )

    $events = @($State.Events | Where-Object { $_.sequence -gt $After })
    return ,$events
}

function Get-ArmDebugSnapshot {
    param(
        [Parameter(Mandatory = $true)]$State,
        [Parameter(Mandatory = $true)][DateTimeOffset]$Now
    )

    Remove-ExpiredArmDebugCommands -State $State -Now $Now | Out-Null
    $client = Get-ArmDebugActiveClient -State $State -Now $Now
    $pageOnline = $null -ne $client
    [pscustomobject]@{
        server = 'ready'
        pageOnline = $pageOnline
        serialConnected = $pageOnline -and [bool]$client.serialConnected
        controllerState = if ($pageOnline) { $client.controllerState } else { 'UNKNOWN' }
        fault = if ($pageOnline) { $client.fault } else { 0 }
        lastHeartbeatAt = if ($pageOnline) { $client.lastHeartbeatAt } else { $null }
        lastEventSequence = [long]($State.NextEventSequence - 1)
        pendingCommands = $State.Commands.Count
    }
}

function New-ArmDebugToken {
    $bytes = New-Object byte[] 32
    $provider = New-Object Security.Cryptography.RNGCryptoServiceProvider
    try {
        $provider.GetBytes($bytes)
    }
    finally {
        $provider.Dispose()
    }
    return (($bytes | ForEach-Object { $_.ToString('x2') }) -join '')
}

Export-ModuleMember -Function @(
    'New-ArmDebugState',
    'Add-ArmDebugCommand',
    'Update-ArmDebugHeartbeat',
    'Get-ArmDebugActiveClient',
    'Take-ArmDebugCommand',
    'Remove-ExpiredArmDebugCommands',
    'Add-ArmDebugEvent',
    'Get-ArmDebugEvents',
    'Get-ArmDebugSnapshot',
    'New-ArmDebugToken'
)

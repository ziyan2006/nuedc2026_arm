$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$port = 18765
$process = Start-Process powershell.exe -WindowStyle Hidden -PassThru -ArgumentList @(
    '-NoProfile',
    '-ExecutionPolicy',
    'Bypass',
    '-File',
    (Join-Path $repoRoot 'tools\start_arm_ui.ps1'),
    '-Port',
    $port,
    '-NoBrowser'
)

try {
    $response = $null
    for ($attempt = 0; $attempt -lt 30 -and $null -eq $response; $attempt++) {
        Start-Sleep -Milliseconds 100
        try {
            $response = Invoke-WebRequest "http://localhost:$port/" -UseBasicParsing
        }
        catch {
        }
    }

    if ($null -eq $response) {
        throw 'UI server did not start'
    }
    if ($response.StatusCode -ne 200) {
        throw "Unexpected home status: $($response.StatusCode)"
    }
    $indexText = [Text.Encoding]::UTF8.GetString($response.RawContentStream.ToArray())
    if ($indexText -notmatch '<h1>.*</h1>') {
        throw 'index.html content missing'
    }

    $moduleResponse = Invoke-WebRequest "http://localhost:$port/app.mjs" -UseBasicParsing
    if ($moduleResponse.Headers['Content-Type'] -notmatch 'text/javascript') {
        throw "Unexpected module MIME: $($moduleResponse.Headers['Content-Type'])"
    }

    try {
        Invoke-WebRequest "http://localhost:$port/..%2FREADME.md" -UseBasicParsing -ErrorAction Stop | Out-Null
        throw 'Path traversal request unexpectedly succeeded'
    }
    catch {
        $statusCode = $_.Exception.Response.StatusCode.value__
        if ($statusCode -notin @(403, 404)) {
            throw
        }
    }

    $sessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
    if (-not (Test-Path -LiteralPath $sessionPath)) {
        throw 'Debug session file missing'
    }
    $session = Get-Content -LiteralPath $sessionPath -Raw | ConvertFrom-Json
    $headers = @{ 'X-Arm-Debug-Token' = $session.token }

    try {
        Invoke-RestMethod "http://localhost:$port/__debug/state" -ErrorAction Stop | Out-Null
        throw 'Unauthenticated debug state unexpectedly succeeded'
    }
    catch {
        if ($_.Exception.Response.StatusCode.value__ -ne 403) { throw }
    }

    $bootstrap = Invoke-RestMethod "http://localhost:$port/__debug/bootstrap"
    if ($bootstrap.token -ne $session.token) {
        throw 'Bootstrap token mismatch'
    }

    $queued = Invoke-RestMethod "http://localhost:$port/__debug/command" `
        -Method Post -Headers $headers -ContentType 'application/json' `
        -Body '{"command":"STATUS"}'
    if ($queued.status -ne 'queued') { throw 'Command was not queued' }

    Invoke-RestMethod "http://localhost:$port/__debug/heartbeat" `
        -Method Post -Headers $headers -ContentType 'application/json' `
        -Body '{"clientId":"test-page","serialConnected":true,"controllerState":"DISABLED","fault":0}' | Out-Null

    $stateJson = & powershell.exe -NoProfile -ExecutionPolicy Bypass `
        -File (Join-Path $repoRoot 'tools\arm_debug.ps1') -State -SessionPath $sessionPath
    if ($LASTEXITCODE -ne 0) { throw 'arm_debug.ps1 -State failed' }
    $cliState = $stateJson | ConvertFrom-Json
    if ($cliState.server -ne 'ready') { throw 'Unexpected CLI state' }

    $next = Invoke-RestMethod "http://localhost:$port/__debug/next?clientId=test-page" -Headers $headers
    if ($next.command -ne 'STATUS') { throw 'Queued command was not delivered' }

    Invoke-RestMethod "http://localhost:$port/__debug/event" `
        -Method Post -Headers $headers -ContentType 'application/json' `
        -Body '{"type":"serial-line","line":"STATUS DISABLED FAULT=0"}' | Out-Null
    $events = Invoke-RestMethod "http://localhost:$port/__debug/events?after=0" -Headers $headers
    if ($events.events.Count -lt 1) { throw 'Debug event missing' }
}
finally {
    if (-not $process.HasExited) {
        Stop-Process -Id $process.Id -Force
    }
    Start-Sleep -Milliseconds 100
    $sessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
    if (Test-Path -LiteralPath $sessionPath) {
        $leftover = Get-Content -LiteralPath $sessionPath -Raw | ConvertFrom-Json
        if ([int]$leftover.pid -eq $process.Id) {
            Remove-Item -LiteralPath $sessionPath -Force
        }
    }
    if (Test-Path -LiteralPath $sessionPath) {
        throw 'Debug session file was not cleaned up'
    }
}

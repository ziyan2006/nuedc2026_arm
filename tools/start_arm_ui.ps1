[CmdletBinding()]
param(
    [ValidateRange(1024, 65535)]
    [int]$Port = 8765,
    [switch]$NoBrowser
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$webRoot = [IO.Path]::GetFullPath((Join-Path $repoRoot 'web'))
$webPrefix = $webRoot.TrimEnd([IO.Path]::DirectorySeparatorChar) + [IO.Path]::DirectorySeparatorChar
$prefix = "http://localhost:$Port/"
$sessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
$mimeTypes = @{
    '.html' = 'text/html; charset=utf-8'
    '.css' = 'text/css; charset=utf-8'
    '.js' = 'text/javascript; charset=utf-8'
    '.mjs' = 'text/javascript; charset=utf-8'
    '.svg' = 'image/svg+xml'
    '.json' = 'application/json; charset=utf-8'
}

Import-Module (Join-Path $PSScriptRoot 'arm_debug_server.psm1') -Force
$token = New-ArmDebugToken
$debugState = New-ArmDebugState -Token $token -Now ([DateTimeOffset]::UtcNow)
$sessionOwned = $false

function Write-JsonResponse {
    param($Context, $Value, [int]$StatusCode = 200)
    $json = $Value | ConvertTo-Json -Depth 8 -Compress
    $bytes = [Text.UTF8Encoding]::new($false).GetBytes($json)
    $Context.Response.StatusCode = $StatusCode
    $Context.Response.ContentType = 'application/json; charset=utf-8'
    $Context.Response.ContentLength64 = $bytes.Length
    $Context.Response.Headers['Cache-Control'] = 'no-store'
    $Context.Response.OutputStream.Write($bytes, 0, $bytes.Length)
    $Context.Response.Close()
}

function Write-EmptyResponse {
    param($Context, [int]$StatusCode = 204)
    $Context.Response.StatusCode = $StatusCode
    $Context.Response.ContentLength64 = 0
    $Context.Response.Close()
}

function Read-JsonRequest {
    param($Context)
    $reader = [IO.StreamReader]::new($Context.Request.InputStream, [Text.Encoding]::UTF8)
    try {
        $text = $reader.ReadToEnd()
    }
    finally {
        $reader.Dispose()
    }
    if ([string]::IsNullOrWhiteSpace($text)) {
        return [pscustomobject]@{}
    }
    return ($text | ConvertFrom-Json)
}

function Test-DebugToken {
    param($Context)
    return $Context.Request.Headers['X-Arm-Debug-Token'] -eq $token
}

function Write-DebugError {
    param($Context, [int]$StatusCode, [string]$Code, [string]$Message = $Code)
    Write-JsonResponse -Context $Context -StatusCode $StatusCode -Value @{
        error = $Code
        message = $Message
    }
}

function Get-RequestPayload {
    param($Body)
    $payload = @{}
    if ($null -ne $Body) {
        foreach ($property in $Body.PSObject.Properties) {
            if ($property.Name -notin @('type', 'sequence', 'timestamp')) {
                $payload[$property.Name] = $property.Value
            }
        }
    }
    return $payload
}

$listener = [Net.HttpListener]::new()
$listener.Prefixes.Add($prefix)

try {
    $listener.Start()
    [IO.Directory]::CreateDirectory((Split-Path -Parent $sessionPath)) | Out-Null
    $sessionJson = [pscustomobject]@{
        baseUrl = $prefix.TrimEnd('/')
        token = $token
        pid = $PID
        createdAt = ([DateTimeOffset]::UtcNow).ToString('o')
    } | ConvertTo-Json -Compress
    [IO.File]::WriteAllText($sessionPath, $sessionJson, [Text.UTF8Encoding]::new($false))
    $sessionOwned = $true
}
catch {
    $listener.Close()
    throw "Unable to start arm UI at $prefix. Port may be in use. $($_.Exception.Message)"
}

Write-Host "Arm UI: $($prefix.TrimEnd('/'))"
Write-Host 'Close this window or press Ctrl+C to stop the local server.'

if (-not $NoBrowser) {
    Start-Process $prefix
}

try {
    while ($listener.IsListening) {
        $context = $listener.GetContext()
        try {
            $method = $context.Request.HttpMethod.ToUpperInvariant()
            $path = $context.Request.Url.AbsolutePath
            $now = [DateTimeOffset]::UtcNow

            if ($path.StartsWith('/__debug/', [StringComparison]::OrdinalIgnoreCase)) {
                if ($path -eq '/__debug/bootstrap' -and $method -eq 'GET') {
                    Write-JsonResponse -Context $context -Value @{
                        token = $token
                        heartbeatMs = 1000
                        pollMs = 200
                    }
                    continue
                }
                if (-not (Test-DebugToken -Context $context)) {
                    Write-DebugError -Context $context -StatusCode 403 -Code 'FORBIDDEN' -Message 'Invalid debug token'
                    continue
                }

                if ($path -eq '/__debug/state' -and $method -eq 'GET') {
                    Write-JsonResponse -Context $context -Value (Get-ArmDebugSnapshot -State $debugState -Now $now)
                    continue
                }

                if ($path -eq '/__debug/command' -and $method -eq 'POST') {
                    try { $body = Read-JsonRequest -Context $context } catch {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_JSON'
                        continue
                    }
                    $command = [string]$body.command
                    $command = $command.Trim()
                    if ([string]::IsNullOrWhiteSpace($command) -or
                        $command.Length -gt 95 -or
                        $command.Contains("`r") -or $command.Contains("`n")) {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_COMMAND'
                        continue
                    }
                    $item = Add-ArmDebugCommand -State $debugState -Command $command -Now $now
                    $event = Add-ArmDebugEvent -State $debugState -Type 'command-queued' -Payload @{
                        commandId = $item.id
                        command = $item.command
                    } -Now $now
                    Write-JsonResponse -Context $context -Value @{
                        id = $item.id
                        status = 'queued'
                        eventSequence = $event.sequence
                        expiresAt = $item.expiresAt
                    }
                    continue
                }

                if ($path -eq '/__debug/events' -and $method -eq 'GET') {
                    $after = 0L
                    $afterText = $context.Request.QueryString['after']
                    if ((-not [string]::IsNullOrWhiteSpace($afterText) -and
                        -not [long]::TryParse($afterText, [ref]$after)) -or $after -lt 0) {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_SEQUENCE'
                        continue
                    }
                    $events = Get-ArmDebugEvents -State $debugState -After $after
                    Write-JsonResponse -Context $context -Value @{
                        events = $events
                        lastSequence = [long]($debugState.NextEventSequence - 1)
                    }
                    continue
                }

                if ($path -eq '/__debug/heartbeat' -and $method -eq 'POST') {
                    try { $body = Read-JsonRequest -Context $context } catch {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_JSON'
                        continue
                    }
                    $clientId = ([string]$body.clientId).Trim()
                    if ([string]::IsNullOrWhiteSpace($clientId) -or $clientId.Length -gt 128) {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_CLIENT_ID'
                        continue
                    }
                    $serialConnected = [bool]$body.serialConnected
                    $controllerState = [string]$body.controllerState
                    $fault = 0
                    if ($null -ne $body.fault) { $fault = [int]$body.fault }
                    $client = Update-ArmDebugHeartbeat -State $debugState -ClientId $clientId `
                        -SerialConnected $serialConnected -ControllerState $controllerState -Fault $fault -Now $now
                    [void](Add-ArmDebugEvent -State $debugState -Type 'page-heartbeat' -Payload @{
                        clientId = $client.clientId
                        serialConnected = $client.serialConnected
                        controllerState = $client.controllerState
                        fault = $client.fault
                    } -Now $now)
                    Write-JsonResponse -Context $context -Value @{ status = 'ok' }
                    continue
                }

                if ($path -eq '/__debug/next' -and $method -eq 'GET') {
                    $clientId = ([string]$context.Request.QueryString['clientId']).Trim()
                    if ([string]::IsNullOrWhiteSpace($clientId)) {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_CLIENT_ID'
                        continue
                    }
                    $item = Take-ArmDebugCommand -State $debugState -ClientId $clientId -Now $now
                    if ($null -eq $item) {
                        Write-EmptyResponse -Context $context
                        continue
                    }
                    Write-JsonResponse -Context $context -Value @{
                        id = $item.id
                        command = $item.command
                        expiresAt = $item.expiresAt
                        eventSequence = [long]($debugState.NextEventSequence - 1)
                    }
                    continue
                }

                if ($path -eq '/__debug/event' -and $method -eq 'POST') {
                    try { $body = Read-JsonRequest -Context $context } catch {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_JSON'
                        continue
                    }
                    $type = ([string]$body.type).Trim()
                    if ([string]::IsNullOrWhiteSpace($type) -or $type.Length -gt 64) {
                        Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_EVENT_TYPE'
                        continue
                    }
                    $event = Add-ArmDebugEvent -State $debugState -Type $type -Payload (Get-RequestPayload -Body $body) -Now $now
                    Write-JsonResponse -Context $context -Value @{ status = 'accepted'; sequence = $event.sequence }
                    continue
                }

                Write-DebugError -Context $context -StatusCode 404 -Code 'NOT_FOUND'
                continue
            }

            $relativePath = [Uri]::UnescapeDataString($path.TrimStart('/'))
            if ([string]::IsNullOrWhiteSpace($relativePath)) {
                $relativePath = 'index.html'
            }

            $candidate = [IO.Path]::GetFullPath(
                (Join-Path $webRoot $relativePath.Replace('/', [IO.Path]::DirectorySeparatorChar))
            )
            $isInsideWebRoot = $candidate.StartsWith($webPrefix, [StringComparison]::OrdinalIgnoreCase)

            if (-not $isInsideWebRoot -or -not (Test-Path -LiteralPath $candidate -PathType Leaf)) {
                $context.Response.StatusCode = 404
                $context.Response.Close()
                continue
            }

            $bytes = [IO.File]::ReadAllBytes($candidate)
            $extension = [IO.Path]::GetExtension($candidate).ToLowerInvariant()
            $contentType = if ($mimeTypes.ContainsKey($extension)) { $mimeTypes[$extension] } else { 'application/octet-stream' }

            $context.Response.StatusCode = 200
            $context.Response.ContentType = $contentType
            $context.Response.ContentLength64 = $bytes.Length
            $context.Response.Headers['Cache-Control'] = 'no-store'
            $context.Response.OutputStream.Write($bytes, 0, $bytes.Length)
            $context.Response.Close()
        }
        catch {
            if ($context.Response.OutputStream.CanWrite) {
                $context.Response.StatusCode = 500
                $context.Response.Close()
            }
            Write-Warning $_.Exception.Message
        }
    }
}
finally {
    $listener.Stop()
    $listener.Close()
    if ($sessionOwned -and (Test-Path -LiteralPath $sessionPath)) {
        try {
            $currentSession = Get-Content -LiteralPath $sessionPath -Raw | ConvertFrom-Json
            if ([int]$currentSession.pid -eq $PID) {
                Remove-Item -LiteralPath $sessionPath -Force
            }
        }
        catch {
            Write-Warning "Unable to clean up debug session: $($_.Exception.Message)"
        }
    }
}

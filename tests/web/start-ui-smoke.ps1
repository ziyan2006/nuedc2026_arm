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
    if ($response.Content -notmatch '机械臂控制台') {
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
}
finally {
    if (-not $process.HasExited) {
        Stop-Process -Id $process.Id -Force
    }
}

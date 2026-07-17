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
$mimeTypes = @{
    '.html' = 'text/html; charset=utf-8'
    '.css' = 'text/css; charset=utf-8'
    '.js' = 'text/javascript; charset=utf-8'
    '.mjs' = 'text/javascript; charset=utf-8'
    '.svg' = 'image/svg+xml'
    '.json' = 'application/json; charset=utf-8'
}

$listener = [Net.HttpListener]::new()
$listener.Prefixes.Add($prefix)

try {
    $listener.Start()
}
catch {
    throw "Unable to start arm UI at $prefix. Port may be in use. $($_.Exception.Message)"
}

Write-Host "Arm UI: $prefix"
Write-Host 'Close this window or press Ctrl+C to stop the local server.'

if (-not $NoBrowser) {
    Start-Process $prefix
}

try {
    while ($listener.IsListening) {
        $context = $listener.GetContext()
        try {
            $relativePath = [Uri]::UnescapeDataString(
                $context.Request.Url.AbsolutePath.TrimStart('/')
            )
            if ([string]::IsNullOrWhiteSpace($relativePath)) {
                $relativePath = 'index.html'
            }

            $candidate = [IO.Path]::GetFullPath(
                (Join-Path $webRoot $relativePath.Replace('/', [IO.Path]::DirectorySeparatorChar))
            )
            $isInsideWebRoot = $candidate.StartsWith(
                $webPrefix,
                [StringComparison]::OrdinalIgnoreCase
            )

            if (-not $isInsideWebRoot -or -not (Test-Path -LiteralPath $candidate -PathType Leaf)) {
                $context.Response.StatusCode = 404
                $context.Response.Close()
                continue
            }

            $bytes = [IO.File]::ReadAllBytes($candidate)
            $extension = [IO.Path]::GetExtension($candidate).ToLowerInvariant()
            $contentType = if ($mimeTypes.ContainsKey($extension)) {
                $mimeTypes[$extension]
            }
            else {
                'application/octet-stream'
            }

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
}

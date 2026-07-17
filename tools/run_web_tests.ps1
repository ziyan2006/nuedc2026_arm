[CmdletBinding()]
param(
    [string]$NodePath
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot

if ([string]::IsNullOrWhiteSpace($NodePath)) {
    $nodeCommand = Get-Command node.exe -ErrorAction SilentlyContinue
    if ($null -ne $nodeCommand) {
        $NodePath = $nodeCommand.Source
    }
    else {
        $NodePath = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\node\bin\node.exe'
    }
}

if (-not (Test-Path -LiteralPath $NodePath -PathType Leaf)) {
    throw "Node.js not found. Pass -NodePath explicitly. Checked: $NodePath"
}

Push-Location $repoRoot
try {
    $tests = @(Get-ChildItem -LiteralPath 'tests\web' -File -Filter '*.test.mjs' |
        Select-Object -ExpandProperty FullName)
    if ($tests.Count -eq 0) {
        throw 'No Web test files found'
    }

    & $NodePath --test @tests
    if ($LASTEXITCODE -ne 0) {
        throw "Web tests failed with exit code $LASTEXITCODE"
    }
}
finally {
    Pop-Location
}

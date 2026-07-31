[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $PSScriptRoot
$vsDevCmd = 'C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\VsDevCmd.bat'
$buildDir = Join-Path $repoRoot 'build\host'

$targets = @(
    @{
        Name = 'f32c_protocol'
        Sources = @(
            'tests\host\test_f32c_protocol.c'
            'firmware\App\Src\f32c_protocol.c'
        )
    }
    @{
        Name = 'arm_kinematics'
        Sources = @(
            'tests\host\test_arm_kinematics.c'
            'firmware\App\Src\arm_kinematics.c'
        )
    }
    @{
        Name = 'gravity_compensation'
        Sources = @(
            'tests\host\test_gravity_compensation.c'
            'firmware\App\Src\gravity_compensation.c'
        )
    }
    @{
        Name = 'command_parser'
        Sources = @(
            'tests\host\test_command_parser.c'
            'firmware\App\Src\command_parser.c'
        )
    }
    @{
        Name = 'lift_controller'
        Sources = @(
            'tests\host\test_lift_controller.c'
            'firmware\App\Src\lift_controller.c'
        )
    }
    @{
        Name = 'lift_persistence'
        Sources = @(
            'tests\host\test_lift_persistence.c'
            'firmware\App\Src\lift_persistence.c'
        )
    }
    @{
        Name = 'rmds_protocol'
        Sources = @(
            'tests\host\test_rmds_protocol.c'
            'firmware\App\Src\rmds_protocol.c'
        )
    }
    @{
        Name = 'ms4005_can_protocol'
        Sources = @(
            'tests\host\test_ms4005_can_protocol.c'
            'firmware\App\Src\ms4005_can_protocol.c'
        )
    }
    @{
        Name = 'arm_calibration_persistence'
        Sources = @(
            'tests\host\test_arm_calibration_persistence.c'
            'firmware\App\Src\arm_calibration_persistence.c'
        )
    }
    @{
        Name = 'wrist_servo'
        Sources = @(
            'tests\host\test_wrist_servo.c'
        )
    }
    @{
        Name = 'arm_controller'
        Sources = @(
            'tests\host\test_arm_controller.c'
            'firmware\App\Src\arm_controller.c'
            'firmware\App\Src\arm_kinematics.c'
            'firmware\App\Src\gravity_compensation.c'
        )
    }
    @{
        Name = 'paper_calibration'
        Sources = @(
            'tests\host\test_paper_calibration.c'
            'firmware\App\Src\paper_calibration.c'
        )
    }
    @{
        Name = 'maix_protocol'
        Sources = @(
            'tests\host\test_maix_protocol.c'
            'firmware\App\Src\maix_protocol.c'
        )
    }
    @{
        Name = 'paper_calibration_persistence'
        Sources = @(
            'tests\host\test_paper_calibration_persistence.c'
            'firmware\App\Src\paper_calibration_persistence.c'
        )
    }
    @{
        Name = 'paper_runtime_errors'
        Sources = @(
            'tests\host\test_paper_runtime_errors.c'
            'firmware\App\Src\paper_runtime_errors.c'
        )
    }
)

if (-not (Test-Path -LiteralPath $vsDevCmd -PathType Leaf)) {
    throw "Visual Studio developer command file not found: $vsDevCmd"
}

New-Item -ItemType Directory -Path $buildDir -Force | Out-Null

$environmentLines = & cmd.exe /d /s /c "`"$vsDevCmd`" -no_logo && set"
if ($LASTEXITCODE -ne 0) {
    throw "VsDevCmd.bat failed with exit code $LASTEXITCODE"
}

foreach ($line in $environmentLines) {
    if ($line -match '^([^=]+)=(.*)$') {
        Set-Item -Path "Env:$($Matches[1])" -Value $Matches[2]
    }
}

foreach ($target in $targets) {
    $targetBuildDir = Join-Path $buildDir $target.Name
    New-Item -ItemType Directory -Path $targetBuildDir -Force | Out-Null

    $sourcePaths = foreach ($source in $target.Sources) {
        $sourcePath = Join-Path $repoRoot $source
        if (-not (Test-Path -LiteralPath $sourcePath -PathType Leaf)) {
            throw "Missing source for $($target.Name): $source"
        }
        $sourcePath
    }

    $exePath = Join-Path $targetBuildDir "$($target.Name).exe"
    $compileArgs = @(
        '/nologo'
        '/W4'
        '/WX'
        '/std:c11'
        "/I$(Join-Path $repoRoot 'firmware\App\Inc')"
        "/I$(Join-Path $repoRoot 'tests\host')"
        "/Fo$targetBuildDir\"
        "/Fe:$exePath"
    ) + $sourcePaths

    & cl.exe @compileArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Compilation failed for $($target.Name) with exit code $LASTEXITCODE"
    }

    & $exePath
    if ($LASTEXITCODE -ne 0) {
        throw "Host test failed for $($target.Name) with exit code $LASTEXITCODE"
    }
}

& (Join-Path $repoRoot 'tests\host\test_rmds_enable_sequence.ps1')

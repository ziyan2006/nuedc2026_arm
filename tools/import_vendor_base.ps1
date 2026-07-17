[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'

$archivePath = 'E:\无刷电机\5.控制例程\F32C电机TTL-F1控制例程（位置闭环）.zip'
$repoRoot = Split-Path -Parent $PSScriptRoot
$tempRoot = Join-Path ([IO.Path]::GetTempPath()) ("f103-vendor-{0}" -f [Guid]::NewGuid().ToString('N'))

function Expand-VendorArchive {
    param(
        [Parameter(Mandatory)]
        [string]$ArchivePath,

        [Parameter(Mandatory)]
        [string]$DestinationPath
    )

    [Text.Encoding]::RegisterProvider([Text.CodePagesEncodingProvider]::Instance)
    $entryNameEncoding = [Text.Encoding]::GetEncoding(936)
    $destinationRoot = [IO.Path]::GetFullPath($DestinationPath).TrimEnd([IO.Path]::DirectorySeparatorChar) + [IO.Path]::DirectorySeparatorChar
    $archiveStream = [IO.File]::OpenRead($ArchivePath)
    $archive = [IO.Compression.ZipArchive]::new(
        $archiveStream,
        [IO.Compression.ZipArchiveMode]::Read,
        $false,
        $entryNameEncoding
    )

    try {
        foreach ($entry in $archive.Entries) {
            $relativePath = $entry.FullName.Replace('/', [IO.Path]::DirectorySeparatorChar)
            if ([string]::IsNullOrWhiteSpace($relativePath)) {
                continue
            }

            $targetPath = [IO.Path]::GetFullPath((Join-Path $DestinationPath $relativePath))
            if (-not $targetPath.StartsWith($destinationRoot, [StringComparison]::OrdinalIgnoreCase)) {
                throw "Archive entry escapes the temporary directory: $($entry.FullName)"
            }

            if ([string]::IsNullOrEmpty($entry.Name)) {
                [IO.Directory]::CreateDirectory($targetPath) | Out-Null
                continue
            }

            [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($targetPath)) | Out-Null
            $entryStream = $entry.Open()
            $targetStream = [IO.File]::Open($targetPath, [IO.FileMode]::Create, [IO.FileAccess]::Write, [IO.FileShare]::None)
            try {
                $entryStream.CopyTo($targetStream)
            }
            finally {
                $targetStream.Dispose()
                $entryStream.Dispose()
            }
        }
    }
    finally {
        $archive.Dispose()
        $archiveStream.Dispose()
    }
}

function Copy-RequiredFile {
    param(
        [Parameter(Mandatory)]
        [string]$SourcePath,

        [Parameter(Mandatory)]
        [string]$DestinationPath,

        [string]$SourceEncodingName
    )

    if (-not (Test-Path -LiteralPath $SourcePath -PathType Leaf)) {
        throw "Required vendor file not found: $SourcePath"
    }

    [Text.Encoding]::RegisterProvider([Text.CodePagesEncodingProvider]::Instance)
    $strictUtf8 = [Text.UTF8Encoding]::new($false, $true)
    $utf8 = [Text.UTF8Encoding]::new($false)
    $vendorEncoding = [Text.Encoding]::GetEncoding(
        936,
        [Text.EncoderFallback]::ExceptionFallback,
        [Text.DecoderFallback]::ExceptionFallback
    )
    $sourceBytes = [IO.File]::ReadAllBytes($SourcePath)

    if ($SourceEncodingName) {
        $sourceEncoding = [Text.Encoding]::GetEncoding(
            $SourceEncodingName,
            [Text.EncoderFallback]::ExceptionFallback,
            [Text.DecoderFallback]::ExceptionFallback
        )
        $destinationBytes = $utf8.GetBytes($sourceEncoding.GetString($sourceBytes))
    }
    else {
        try {
            $null = $strictUtf8.GetString($sourceBytes)
            $destinationBytes = $sourceBytes
        }
        catch [Text.DecoderFallbackException] {
            $destinationBytes = $utf8.GetBytes($vendorEncoding.GetString($sourceBytes))
        }
    }

    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($DestinationPath)) | Out-Null
    [IO.File]::WriteAllBytes($DestinationPath, $destinationBytes)
}

if (-not (Test-Path -LiteralPath $archivePath -PathType Leaf)) {
    throw "Vendor archive not found: $archivePath"
}

[IO.Directory]::CreateDirectory($tempRoot) | Out-Null

Expand-VendorArchive -ArchivePath $archivePath -DestinationPath $tempRoot

    $projects = @(Get-ChildItem -LiteralPath $tempRoot -Recurse -File -Filter 'MiniBalance.uvprojx')
    if ($projects.Count -ne 1) {
        throw "Expected exactly one MiniBalance.uvprojx, found $($projects.Count)"
    }

    $vendorRoot = Split-Path -Parent $projects[0].Directory.FullName

    $requiredFiles = @(
        @{ Source = 'MiniBalance_COER\core_cm3.c'; Destination = 'firmware\CMSIS\core_cm3.c' }
        @{ Source = 'MiniBalance_COER\core_cm3.h'; Destination = 'firmware\CMSIS\core_cm3.h' }
        @{ Source = 'MiniBalance_COER\startup_stm32f10x_md.s'; Destination = 'firmware\CMSIS\startup_stm32f10x_md.s' }
        @{ Source = 'USER\system_stm32f10x.c'; Destination = 'firmware\Core\Src\system_stm32f10x.c' }
        @{ Source = 'USER\system_stm32f10x.h'; Destination = 'firmware\Core\Inc\system_stm32f10x.h' }
        @{ Source = 'USER\stm32f10x.h'; Destination = 'firmware\Core\Inc\stm32f10x.h'; SourceEncodingName = 'windows-1252' }
        @{ Source = 'USER\stm32f10x_conf.h'; Destination = 'firmware\Core\Inc\stm32f10x_conf.h' }
    )

    foreach ($file in $requiredFiles) {
        Copy-RequiredFile `
            -SourcePath (Join-Path $vendorRoot $file.Source) `
            -DestinationPath (Join-Path $repoRoot $file.Destination) `
            -SourceEncodingName $file.SourceEncodingName
    }

    $driverMappings = @(
        @{ Source = 'STM32F10x_FWLib\inc'; Destination = 'firmware\Drivers\STM32F10x_StdPeriph_Driver\inc' }
        @{ Source = 'STM32F10x_FWLib\src'; Destination = 'firmware\Drivers\STM32F10x_StdPeriph_Driver\src' }
    )

    foreach ($mapping in $driverMappings) {
        $sourceDirectory = Join-Path $vendorRoot $mapping.Source
        if (-not (Test-Path -LiteralPath $sourceDirectory -PathType Container)) {
            throw "Required vendor directory not found: $sourceDirectory"
        }

        $sourceFiles = @(Get-ChildItem -LiteralPath $sourceDirectory -Recurse -Force -File | Sort-Object -Property FullName)
        if ($sourceFiles.Count -eq 0) {
            throw "Vendor directory is empty: $sourceDirectory"
        }

        $destinationDirectory = Join-Path $repoRoot $mapping.Destination
        [IO.Directory]::CreateDirectory($destinationDirectory) | Out-Null
        $sourceDirectories = @(Get-ChildItem -LiteralPath $sourceDirectory -Recurse -Force -Directory | Sort-Object -Property FullName)
        foreach ($sourceSubdirectory in $sourceDirectories) {
            $relativeSubdirectory = $sourceSubdirectory.FullName.Substring($sourceDirectory.Length + 1)
            [IO.Directory]::CreateDirectory((Join-Path $destinationDirectory $relativeSubdirectory)) | Out-Null
        }
        foreach ($sourceFile in $sourceFiles) {
            $relativeSourcePath = $sourceFile.FullName.Substring($sourceDirectory.Length + 1)
            Copy-RequiredFile `
                -SourcePath $sourceFile.FullName `
                -DestinationPath (Join-Path $destinationDirectory $relativeSourcePath)
        }
    }

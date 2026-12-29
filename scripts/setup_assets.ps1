<#
.SYNOPSIS
    Assemble and verify Nova-C IM-3 lunar .pak tile pyramids for Windows (RTX 3060 Step 10).

.DESCRIPTION
    Supports either:
      1. Downloading from a Google Drive folder ID (via rclone or gdown if installed), OR
      2. Assembling/verifying from a local directory (-SourceDir) containing the .pak files
         or split chunks (*.pak.part00, *.pak.part01, ...).
    Performs atomic temp-file reassembly, exact byte-size + SHA-256 verification against
    SHA256SUMS, optional 'pak_tiles verify', and prints exact NOVA_TILES_PAK setup commands.

.EXAMPLE
    .\scripts\setup_assets.ps1 -SourceDir "C:\Users\Darren\Downloads\phase3-visual-paks" -TargetDir "D:\nova-c-im3-paks"
.EXAMPLE
    .\scripts\setup_assets.ps1 -DriveFolderId "11P8RavvRqZkQlyFePlIyJhkNrlAyr2Qa" -TargetDir "D:\nova-c-im3-paks" -SkipIfVerified
#>
[CmdletBinding()]
param(
    [string]$DriveFolderId = "",
    [string]$SourceDir = "",
    [string]$TargetDir = (Join-Path $env:USERPROFILE "nova-c-im3-paks"),
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path,
    [switch]$SkipIfVerified,
    [switch]$Force,
    [switch]$VerifyPak,
    [switch]$SetUserEnv
)

$ErrorActionPreference = "Stop"

$Expected = @(
    @{ Name = "height_l0_l8.pak"; Bytes = [int64]19100308727; Sha256 = "cc6334144f1e9aa45e1e9182a73128994652be653978a0d02efabbae8e6bcc27" },
    @{ Name = "albedo_l0_l7.pak"; Bytes = [int64]3284298769; Sha256 = "57bdce8a0405b6d1ed93f9fd88a5a8b46ee122f6ebe34306ea6de95d25f58b65" }
)

$ShaFile = Join-Path $RepoRoot "SHA256SUMS"
if (Test-Path -LiteralPath $ShaFile) {
    $Parsed = @{}
    foreach ($line in Get-Content -LiteralPath $ShaFile) {
        if ($line -match '^([0-9a-fA-F]{64})\s+\*?(.+)$') {
            $Parsed[$Matches[2].Trim()] = $Matches[1].ToLowerInvariant()
        }
    }
    foreach ($item in $Expected) {
        if ($Parsed.ContainsKey($item.Name)) {
            $item.Sha256 = $Parsed[$item.Name]
        }
    }
}

function Test-PakVerified {
    param([hashtable]$Item, [string]$Dir)
    $path = Join-Path $Dir $Item.Name
    if (-not (Test-Path -LiteralPath $path)) { return $false }
    $len = (Get-Item -LiteralPath $path).Length
    if ($len -ne $Item.Bytes) {
        Write-Host ("  [FAIL] {0}: size {1} != expected {2}" -f $Item.Name, $len, $Item.Bytes) -ForegroundColor Red
        return $false
    }
    Write-Host ("  [HASH] Verifying SHA-256 of {0} ({1:N2} GiB)..." -f $Item.Name, ($len / 1GB))
    $hash = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($hash -ne $Item.Sha256) {
        Write-Host ("  [FAIL] {0}: sha256 {1} != expected {2}" -f $Item.Name, $hash, $Item.Sha256) -ForegroundColor Red
        return $false
    }
    Write-Host ("  [OK]   {0} verified ({1} bytes, sha256 match)" -f $Item.Name, $len) -ForegroundColor Green
    return $true
}

function Invoke-AssembleFromChunks {
    param([string]$PakName, [string[]]$ChunkPaths, [string]$DestPath)
    $tmpPath = "$DestPath.tmp.$PID"
    Write-Host ("  [JOIN] Assembling {0} from {1} chunks -> {2}" -f $PakName, $ChunkPaths.Count, $tmpPath)
    $outStream = [System.IO.File]::Open($tmpPath, [System.IO.FileMode]::Create, [System.IO.FileAccess]::Write, [System.IO.FileShare]::None)
    try {
        $buf = New-Object byte[] (8 * 1024 * 1024)
        foreach ($chunk in ($ChunkPaths | Sort-Object)) {
            $inStream = [System.IO.File]::OpenRead($chunk)
            try {
                while (($read = $inStream.Read($buf, 0, $buf.Length)) -gt 0) {
                    $outStream.Write($buf, 0, $read)
                }
            } finally {
                $inStream.Dispose()
            }
        }
        $outStream.Flush()
    } catch {
        $outStream.Dispose()
        if (Test-Path -LiteralPath $tmpPath) { Remove-Item -LiteralPath $tmpPath -Force }
        throw
    }
    $outStream.Dispose()
    Move-Item -LiteralPath $tmpPath -Destination $DestPath -Force
}

New-Item -ItemType Directory -Path $TargetDir -Force | Out-Null
$TargetDir = (Resolve-Path -LiteralPath $TargetDir).Path
Write-Host "=== Nova-C IM-3 Asset Setup ===" -ForegroundColor Cyan
Write-Host "Target directory: $TargetDir"

$AllAlreadyOk = $true
if ($SkipIfVerified -and -not $Force) {
    foreach ($item in $Expected) {
        if (-not (Test-PakVerified -Item $item -Dir $TargetDir)) {
            $AllAlreadyOk = $false
            break
        }
    }
} else {
    $AllAlreadyOk = $false
}

if (-not $AllAlreadyOk) {
    $WorkSource = $SourceDir
    if ([string]::IsNullOrWhiteSpace($WorkSource) -and -not [string]::IsNullOrWhiteSpace($DriveFolderId)) {
        $DownloadDir = Join-Path $TargetDir "_drive_download"
        New-Item -ItemType Directory -Path $DownloadDir -Force | Out-Null
        if (Get-Command rclone -ErrorAction SilentlyContinue) {
            Write-Host "Downloading Drive folder $DriveFolderId with rclone..."
            & rclone copy --drive-root-folder-id $DriveFolderId "gdrive:" $DownloadDir --progress
            if ($LASTEXITCODE -ne 0) { throw "rclone copy failed (exit $LASTEXITCODE)" }
        } elseif (Get-Command gdown -ErrorAction SilentlyContinue) {
            Write-Host "Downloading Drive folder $DriveFolderId with gdown..."
            & gdown --folder "https://drive.google.com/drive/folders/$DriveFolderId" -O $DownloadDir
            if ($LASTEXITCODE -ne 0) { throw "gdown failed (exit $LASTEXITCODE)" }
        } else {
            throw "Neither rclone nor gdown is installed. Download the .pak files from https://drive.google.com/drive/folders/$DriveFolderId manually and re-run with -SourceDir <download_folder>."
        }
        $WorkSource = $DownloadDir
    }

    if (-not [string]::IsNullOrWhiteSpace($WorkSource)) {
        $WorkSource = (Resolve-Path -LiteralPath $WorkSource).Path
        foreach ($item in $Expected) {
            $dest = Join-Path $TargetDir $item.Name
            if (-not $Force -and (Test-Path -LiteralPath $dest) -and ((Get-Item -LiteralPath $dest).Length -eq $item.Bytes)) {
                Write-Host ("  [SKIP] {0} already present with expected size; will verify SHA-256." -f $item.Name)
                continue
            }
            $direct = Join-Path $WorkSource $item.Name
            $chunks = @(Get-ChildItem -LiteralPath $WorkSource -Filter "$($item.Name).part*" -File -ErrorAction SilentlyContinue | Select-Object -ExpandProperty FullName)
            if (Test-Path -LiteralPath $direct) {
                if ((Resolve-Path -LiteralPath $direct).Path -ne $dest) {
                    $tmp = "$dest.tmp.$PID"
                    Write-Host ("  [COPY] {0} -> {1}" -f $direct, $dest)
                    Copy-Item -LiteralPath $direct -Destination $tmp -Force
                    Move-Item -LiteralPath $tmp -Destination $dest -Force
                }
            } elseif ($chunks.Count -gt 0) {
                Invoke-AssembleFromChunks -PakName $item.Name -ChunkPaths $chunks -DestPath $dest
            } else {
                Write-Warning ("Could not find {0} or {0}.part* in {1}" -f $item.Name, $WorkSource)
            }
        }
    }

    Write-Host "Verifying final .pak archives..." -ForegroundColor Cyan
    foreach ($item in $Expected) {
        if (-not (Test-PakVerified -Item $item -Dir $TargetDir)) {
            throw "Verification failed for $($item.Name). Re-download or check disk integrity."
        }
    }
}

if ($VerifyPak) {
    $PakBin = Join-Path $RepoRoot "target\release\pak_tiles.exe"
    if (-not (Test-Path -LiteralPath $PakBin)) {
        $PakBin = Join-Path $RepoRoot "target\debug\pak_tiles.exe"
    }
    if (Test-Path -LiteralPath $PakBin) {
        foreach ($item in $Expected) {
            $p = Join-Path $TargetDir $item.Name
            Write-Host "Running pak_tiles verify on $p ..."
            & $PakBin verify $p
            if ($LASTEXITCODE -ne 0) { throw "pak_tiles verify failed on $p" }
        }
    } else {
        Write-Warning "pak_tiles.exe not built yet; run cargo build --release --bin pak_tiles first to use -VerifyPak."
    }
}

if ($SetUserEnv) {
    [Environment]::SetEnvironmentVariable("NOVA_TILES_PAK", $TargetDir, "User")
    Write-Host "Saved user environment variable NOVA_TILES_PAK=$TargetDir" -ForegroundColor Green
}

Write-Host ""
Write-Host "=== Ready! Set NOVA_TILES_PAK in PowerShell ===" -ForegroundColor Green
Write-Host ('  $env:NOVA_TILES_PAK = "' + $TargetDir + '"')
Write-Host ('  [Environment]::SetEnvironmentVariable("NOVA_TILES_PAK", "' + $TargetDir + '", "User")')

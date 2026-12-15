<#
.SYNOPSIS
  Build and package NestCraft for Windows x64.

.DESCRIPTION
  Produces, in $env:DIST (default: dist/nestcraft):
    nestcraft-<version>-windows-x64-portable.zip  nestcraft.exe + licences
    nestcraft-windows-x64-portable.zip            unversioned alias for stable links
    nestcraft-<version>-windows-x64.exe           standalone executable
    SHA256SUMS.txt                                SHA-256 checksums for all artifacts
#>
param(
  [string] $Version = '',
  [switch] $SkipBuild
)
$ErrorActionPreference = 'Stop'
$Root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path

function Find-VcVars64 {
  $candidates = @(
    'C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\18\Professional\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\18\Enterprise\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat'
  )
  return ($candidates | Where-Object { Test-Path $_ } | Select-Object -First 1)
}

function Invoke-Native([string] $What, [scriptblock] $Block) {
  Write-Output "==> $What"
  $prevEap = $ErrorActionPreference
  $ErrorActionPreference = 'Continue'
  try {
    & $Block
    $code = $LASTEXITCODE
  } finally {
    $ErrorActionPreference = $prevEap
  }
  if ($code -ne 0) { throw "$What failed with exit code $code" }
}

if (-not $Version) {
  $Version = $env:NESTCRAFT_VERSION
}
if (-not $Version) {
  $inPkg = $false
  foreach ($line in Get-Content (Join-Path $Root 'Cargo.toml')) {
    if ($line -match '^\s*\[') { $inPkg = ($line.Trim() -eq '[workspace.package]'); continue }
    if ($inPkg -and $line -match '^\s*version\s*=\s*"([^"]+)"') { $Version = $Matches[1]; break }
  }
}
if (-not $Version) { throw 'could not read [workspace.package] version from Cargo.toml' }
$Version = $Version.Trim()
if ($Version.StartsWith('nestcraft-v')) {
  $Version = $Version.Substring('nestcraft-v'.Length)
}
$Version = $Version.TrimStart('v')
$env:NESTCRAFT_VERSION = $Version

$Target = 'x86_64-pc-windows-msvc'
$Dist = if ($env:DIST) { $env:DIST } else { Join-Path $Root 'dist\nestcraft' }
$TargetDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $Root 'target' }
New-Item -ItemType Directory -Force -Path $Dist | Out-Null
Get-ChildItem -Path $Dist -File -ErrorAction SilentlyContinue |
  Where-Object { $_.Name -like 'nestcraft-*.zip' -or $_.Name -like 'nestcraft-*.exe' -or $_.Name -eq 'SHA256SUMS.txt' } |
  Remove-Item -Force -ErrorAction SilentlyContinue

Write-Output "NestCraft $Version for Windows x64 ($Target)"

if (-not $SkipBuild) {
  $env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS = '-C target-feature=+crt-static'
  Push-Location $Root
  try {
    $hasLinker = $null -ne (Get-Command link.exe -ErrorAction SilentlyContinue)
    if ($hasLinker) {
      Invoke-Native "cargo build --release --locked -p nestcraft --target $Target" {
        cargo build --release --locked -p nestcraft --target $Target
      }
    } else {
      $vcvars = Find-VcVars64
      if ($vcvars) {
        Invoke-Native "cargo build --release --locked -p nestcraft --target $Target (MSVC env)" {
          cmd /c "call `"$vcvars`" >nul && cargo build --release --locked -p nestcraft --target $Target"
        }
      } else {
        Invoke-Native "cargo build --release --locked -p nestcraft --target $Target" {
          cargo build --release --locked -p nestcraft --target $Target
        }
      }
    }
  } finally {
    Pop-Location
  }
}

$Bin = Join-Path $TargetDir "$Target\release\nestcraft.exe"
if (-not (Test-Path $Bin)) { throw "missing built binary at $Bin" }

$Stage = Join-Path $TargetDir 'nestcraft-windows-package\x64'
Remove-Item -Recurse -Force $Stage -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force -Path $Stage | Out-Null

Copy-Item $Bin (Join-Path $Stage 'nestcraft.exe')
foreach ($doc in @('LICENSE', 'THIRD-PARTY-LICENSES.txt')) {
  $p = Join-Path $Root $doc
  if (Test-Path $p) { Copy-Item $p $Stage }
}

$StandaloneExe = Join-Path $Dist "nestcraft-$Version-windows-x64.exe"
Copy-Item $Bin $StandaloneExe -Force

$PortableZip = Join-Path $Dist "nestcraft-$Version-windows-x64-portable.zip"
$AliasZip = Join-Path $Dist 'nestcraft-windows-x64-portable.zip'
Remove-Item -Force $PortableZip, $AliasZip -ErrorAction SilentlyContinue
Compress-Archive -Path (Join-Path $Stage '*') -DestinationPath $PortableZip
Copy-Item $PortableZip $AliasZip -Force

$SumsPath = Join-Path $Dist 'SHA256SUMS.txt'
$Files = Get-ChildItem -Path $Dist -File | Where-Object { $_.Name -ne 'SHA256SUMS.txt' } | Sort-Object Name
$Lines = foreach ($f in $Files) {
  $hash = (Get-FileHash -Algorithm SHA256 -Path $f.FullName).Hash.ToLowerInvariant()
  "$hash  $($f.Name)"
}
Set-Content -Path $SumsPath -Value $Lines -Encoding Ascii

Write-Output "Packaged artifacts in ${Dist}:"
Get-ChildItem -Path $Dist -File | ForEach-Object { Write-Output "  $($_.Name) ($($_.Length) bytes)" }

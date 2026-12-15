<#
.SYNOPSIS
  Build NestCraft locally for Windows x64 and publish the executable to GitHub Releases.

.DESCRIPTION
  Compiles ONLY NestCraft (never SolidCraft) locally on this PC into `dist\nestcraft\`:
    - nestcraft-<version>-windows-x64.exe           standalone executable
    - nestcraft-<version>-windows-x64-portable.zip  portable zip (nestcraft.exe + licenses)
    - nestcraft-windows-x64-portable.zip            unversioned alias
    - SHA256SUMS.txt                                SHA-256 checksums

  Unless -LocalOnly is specified, pushes the branch and `nestcraft-v<version>` tag to GitHub,
  creates the GitHub Release, and uploads the compiled binaries directly so other Windows PCs
  can download or one-click auto-update without ever building from source or waiting on GitHub Actions.

.EXAMPLE
  .\scripts\release.ps1
  Builds NestCraft locally for the next patch version and uploads the executable to GitHub Releases.

.EXAMPLE
  .\scripts\release.ps1 0.1.0 -Republish
  Builds NestCraft 0.1.0 locally and attaches the compiled executable to an existing nestcraft-v0.1.0 tag.

.EXAMPLE
  .\scripts\release.ps1 -LocalOnly
  Builds nestcraft.exe + portable zip into dist\nestcraft\ without pushing or uploading to GitHub.

.EXAMPLE
  .\scripts\release.ps1 -Bump minor -Notes "Added 3D nesting improvements"

.EXAMPLE
  .\scripts\release.ps1 -DryRun
  Shows what would happen without building or pushing anything.
#>
[CmdletBinding()]
param(
  [Parameter(Position = 0)]
  [string] $Version = '',

  [ValidateSet('patch', 'minor', 'major')]
  [string] $Bump = 'patch',

  [string] $Notes = '',

  [switch] $SkipTests,
  [switch] $LocalOnly,
  [switch] $Republish,
  [switch] $DryRun,
  [switch] $Yes
)

$ErrorActionPreference = 'Stop'
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
$Root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

function Write-Step([string] $Message) {
  Write-Host "==> $Message" -ForegroundColor Cyan
}

function Invoke-Checked([string] $Label, [scriptblock] $Block) {
  Write-Step $Label
  $prevEap = $ErrorActionPreference
  $ErrorActionPreference = 'Continue'
  try {
    & $Block
    $code = $LASTEXITCODE
  } finally {
    $ErrorActionPreference = $prevEap
  }
  if ($code -ne 0) {
    throw "$Label failed (exit code $code)"
  }
}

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

function Get-HighestNestCraftVersion {
  $tags = @(git tag -l 'nestcraft-v*')
  $best = $null
  foreach ($t in $tags) {
    if ($t -match '^nestcraft-v(\d+)\.(\d+)\.(\d+)$') {
      $cand = [pscustomobject]@{
        Major = [int]$Matches[1]
        Minor = [int]$Matches[2]
        Patch = [int]$Matches[3]
        Tag   = $t
      }
      if ($null -eq $best `
          -or $cand.Major -gt $best.Major `
          -or ($cand.Major -eq $best.Major -and $cand.Minor -gt $best.Minor) `
          -or ($cand.Major -eq $best.Major -and $cand.Minor -eq $best.Minor -and $cand.Patch -gt $best.Patch)) {
        $best = $cand
      }
    }
  }
  return $best
}

function Get-GitHubToken {
  if ($env:GH_TOKEN -and $env:GH_TOKEN.Trim()) {
    return $env:GH_TOKEN.Trim()
  }
  if ($env:GITHUB_TOKEN -and $env:GITHUB_TOKEN.Trim()) {
    return $env:GITHUB_TOKEN.Trim()
  }

  if (Get-Command gh -ErrorAction SilentlyContinue) {
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
      $tok = (gh auth token 2>$null | Out-String).Trim()
      if ($LASTEXITCODE -eq 0 -and $tok) {
        return $tok
      }
    } finally {
      $ErrorActionPreference = $prevEap
    }
  }

  # Reuse the GitHub credentials already stored by Git Credential Manager for `git push`.
  $psi = New-Object System.Diagnostics.ProcessStartInfo
  $psi.FileName = 'git'
  $psi.Arguments = 'credential fill'
  $psi.UseShellExecute = $false
  $psi.RedirectStandardInput = $true
  $psi.RedirectStandardOutput = $true
  $psi.RedirectStandardError = $true
  $psi.CreateNoWindow = $true
  $proc = [System.Diagnostics.Process]::Start($psi)
  try {
    $proc.StandardInput.Write("protocol=https`nhost=github.com`n`n")
    $proc.StandardInput.Close()
    $out = $proc.StandardOutput.ReadToEnd()
    $proc.WaitForExit(15000) | Out-Null
    if ($proc.ExitCode -eq 0) {
      foreach ($line in ($out -split "`r?`n")) {
        if ($line -match '^password=(.+)$') {
          return $Matches[1].Trim()
        }
      }
    }
  } finally {
    $proc.Dispose()
  }

  return $null
}

function Get-GitHubHeaders([string] $Token) {
  return @{
    Authorization          = "Bearer $Token"
    Accept                 = 'application/vnd.github+json'
    'X-GitHub-Api-Version' = '2022-11-28'
    'User-Agent'           = 'NestCraft-Release-Script'
  }
}

function Get-ExistingRelease([string] $OwnerRepo, [string] $Tag, [hashtable] $Headers) {
  $url = "https://api.github.com/repos/$OwnerRepo/releases/tags/$Tag"
  try {
    return Invoke-RestMethod -Method Get -Uri $url -Headers $Headers
  } catch {
    $resp = $_.Exception.Response
    if ($resp -and [int]$resp.StatusCode -eq 404) {
      return $null
    }
    throw
  }
}

function Publish-GitHubRelease(
  [string] $OwnerRepo,
  [string] $Tag,
  [string] $ResolvedVersion,
  [string] $ReleaseNotes,
  [string] $DistDir,
  [string] $Token
) {
  $headers = Get-GitHubHeaders $Token
  $release = Get-ExistingRelease -OwnerRepo $OwnerRepo -Tag $Tag -Headers $headers

  if ($null -eq $release) {
    Write-Step "Creating GitHub Release '$Tag' on $OwnerRepo"
    $payload = @{
      tag_name               = $Tag
      name                   = "NestCraft $ResolvedVersion"
      draft                  = $false
      prerelease             = [bool]($ResolvedVersion -match '-')
      generate_release_notes = [bool](-not $ReleaseNotes)
    }
    if ($ReleaseNotes) {
      $payload.body = $ReleaseNotes
    }
    $bodyJson = $payload | ConvertTo-Json -Depth 4
    $bodyBytes = [System.Text.Encoding]::UTF8.GetBytes($bodyJson)
    $release = Invoke-RestMethod `
      -Method Post `
      -Uri "https://api.github.com/repos/$OwnerRepo/releases" `
      -Headers $headers `
      -ContentType 'application/json; charset=utf-8' `
      -Body $bodyBytes
  } else {
    Write-Step "Updating existing GitHub Release '$Tag' (id $($release.id))"
  }

  $existingAssets = @()
  if ($release.assets) {
    $existingAssets = @($release.assets)
  }

  $files = @(Get-ChildItem -Path $DistDir -File | Sort-Object Name)
  if ($files.Count -eq 0) {
    throw "No release artifacts found in $DistDir"
  }

  foreach ($file in $files) {
    $dup = $existingAssets | Where-Object { $_.name -eq $file.Name } | Select-Object -First 1
    if ($dup) {
      Write-Step "Replacing existing asset '$($file.Name)'"
      Invoke-RestMethod `
        -Method Delete `
        -Uri "https://api.github.com/repos/$OwnerRepo/releases/assets/$($dup.id)" `
        -Headers $headers | Out-Null
    }

    $contentType = switch ($file.Extension.ToLowerInvariant()) {
      '.zip' { 'application/zip' }
      '.txt' { 'text/plain; charset=utf-8' }
      default { 'application/octet-stream' }
    }
    $escapedName = [System.Uri]::EscapeDataString($file.Name)
    $uploadUrl = "https://uploads.github.com/repos/$OwnerRepo/releases/$($release.id)/assets?name=$escapedName"
    $sizeMb = [math]::Round($file.Length / 1MB, 2)
    Write-Step "Uploading $($file.Name) ($sizeMb MB)"
    Invoke-RestMethod `
      -Method Post `
      -Uri $uploadUrl `
      -Headers $headers `
      -ContentType $contentType `
      -InFile $file.FullName | Out-Null
  }

  return $release
}

Push-Location $Root
try {
  if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    throw 'git is not installed or not on PATH.'
  }

  $branch = (git rev-parse --abbrev-ref HEAD).Trim()
  if ($LASTEXITCODE -ne 0 -or -not $branch -or $branch -eq 'HEAD') {
    throw 'Could not determine current git branch (detached HEAD?). Switch to your branch (e.g. sls-dev) first.'
  }

  $originUrl = (git remote get-url origin).Trim()
  if ($LASTEXITCODE -ne 0 -or -not $originUrl) {
    throw 'Git remote "origin" is not configured.'
  }
  $repoWebUrl = $originUrl -replace '\.git$', ''
  if ($repoWebUrl -match '^git@github\.com:(.+)$') {
    $repoWebUrl = "https://github.com/$($Matches[1])"
  }
  $ownerRepo = ''
  if ($repoWebUrl -match '^https?://github\.com/([^/]+/[^/]+)$') {
    $ownerRepo = $Matches[1]
  }
  if (-not $LocalOnly -and -not $ownerRepo) {
    throw "Could not parse GitHub owner/repo from origin URL '$originUrl'."
  }

  # 1. Check working tree cleanliness (required for GitHub releases; warning-only for -LocalOnly/-DryRun)
  $dirty = @(git status --porcelain)
  if ($dirty.Count -gt 0) {
    if ($DryRun -or $LocalOnly) {
      Write-Warning "Working tree has $($dirty.Count) uncommitted change(s)."
    } else {
      Write-Host ''
      Write-Host 'You have uncommitted changes in your workspace:' -ForegroundColor Yellow
      git status -s
      Write-Host ''
      Write-Host 'Please commit your changes before releasing (or pass -LocalOnly to build locally without publishing):' -ForegroundColor Yellow
      Write-Host '  git add -A'
      Write-Host '  git commit -m "Describe your changes"'
      Write-Host '  .\scripts\release.ps1'
      exit 1
    }
  }

  # 2. Fetch existing tags from GitHub so version detection is up to date
  if ($DryRun -or $LocalOnly) {
    Write-Step 'Using local tags for version detection'
  } else {
    Invoke-Checked 'Fetching existing tags from GitHub' {
      git fetch origin --tags
    }
  }

  # 3. Determine version
  $latest = Get-HighestNestCraftVersion
  if ($Version) {
    $resolved = $Version.Trim()
    if ($resolved.StartsWith('nestcraft-v')) {
      $resolved = $resolved.Substring('nestcraft-v'.Length)
    } elseif ($resolved.StartsWith('v')) {
      $resolved = $resolved.Substring(1)
    }
    if ($resolved -notmatch '^\d+\.\d+\.\d+(-[0-9A-Za-z.-]+)?$') {
      throw "Invalid version '$Version'. Use semantic version format like 0.1.0 or 0.2.1."
    }
  } elseif ($null -eq $latest) {
    $resolved = '0.1.0'
  } else {
    switch ($Bump) {
      'major' { $resolved = "$($latest.Major + 1).0.0" }
      'minor' { $resolved = "$($latest.Major).$($latest.Minor + 1).0" }
      default { $resolved = "$($latest.Major).$($latest.Minor).$($latest.Patch + 1)" }
    }
  }

  $tag = "nestcraft-v$resolved"
  $prevEap = $ErrorActionPreference
  $ErrorActionPreference = 'Continue'
  $existing = git rev-parse -q --verify "refs/tags/$tag" 2>$null
  $tagCheckCode = $LASTEXITCODE
  $ErrorActionPreference = $prevEap
  $tagExists = ($tagCheckCode -eq 0 -and $existing)
  if ($tagExists -and -not $LocalOnly -and -not $Republish) {
    throw "Tag '$tag' already exists. Pick a newer version (e.g. .\scripts\release.ps1 -Bump patch), or pass -Republish to rebuild and upload binaries to '$tag'."
  }

  $distDir = Join-Path $Root 'dist\nestcraft'
  $packageScript = Join-Path $Root 'packaging\windows\nestcraft-package.ps1'
  $commitSummary = (git log -1 --format='%h %s').Trim()
  $latestLabel = if ($null -ne $latest) { $latest.Tag } else { '(none - first release)' }
  $notesTrimmed = $Notes.Trim()
  $notesLabel = if ($notesTrimmed) { $notesTrimmed } else { '(auto-generated by GitHub from commits)' }
  $releaseUrl = "$repoWebUrl/releases/tag/$tag"
  $modeLabel = if ($LocalOnly) { 'Local build only (dist\nestcraft\)' } elseif ($Republish -and $tagExists) { "Local build + upload binaries to existing tag $tag" } else { "Local build + direct upload to GitHub Release ($ownerRepo)" }

  Write-Host ''
  Write-Host 'NestCraft Release Summary' -ForegroundColor Green
  Write-Host '-------------------------' -ForegroundColor Green
  Write-Host "  Mode:          $modeLabel"
  Write-Host "  Target app:    NestCraft ONLY (nestcraft.exe, Windows x64)"
  Write-Host "  Branch:        $branch"
  Write-Host "  Commit:        $commitSummary"
  Write-Host "  Previous tag:  $latestLabel"
  Write-Host "  New version:   $resolved  (tag: $tag)"
  Write-Host "  Output folder: $distDir"
  if (-not $LocalOnly) {
    Write-Host "  Release notes: $notesLabel"
  }
  Write-Host "  Run tests:     $(if ($SkipTests) { 'No (-SkipTests)' } else { 'Yes (cargo test -p nestcraft-core -p nestcraft)' })"
  Write-Host ''

  if ($DryRun) {
    Write-Host '[DRY RUN] Would execute:' -ForegroundColor Yellow
    if (-not $SkipTests) {
      Write-Host '  cargo test -p nestcraft-core -p nestcraft'
    }
    Write-Host "  & `"$packageScript`" -Version $resolved"
    if (-not $LocalOnly) {
      Write-Host "  git push origin $branch"
      if (-not $tagExists) {
        if ($notesTrimmed) {
          Write-Host "  git tag -a $tag -m `"$notesTrimmed`""
        } else {
          Write-Host "  git tag $tag"
        }
        Write-Host "  git push origin $tag"
      }
      Write-Host "  Upload dist\nestcraft\* to GitHub Release $tag on $ownerRepo"
      Write-Host ''
      Write-Host "Release page URL: $releaseUrl"
    }
    exit 0
  }

  # Verify GitHub auth upfront before spending time compiling
  $ghToken = $null
  if (-not $LocalOnly) {
    Write-Step 'Checking GitHub authentication'
    $ghToken = Get-GitHubToken
    if (-not $ghToken) {
      throw 'Could not find a GitHub token. Set $env:GH_TOKEN (or $env:GITHUB_TOKEN) with repo access, or sign in with Git Credential Manager / gh auth login.'
    }
  }

  if (-not $Yes) {
    $prompt = if ($LocalOnly) { "Build NestCraft $resolved locally into $distDir? [y/N]" } else { "Build NestCraft $resolved locally and publish binaries to GitHub ($tag)? [y/N]" }
    $answer = Read-Host $prompt
    if ($answer -notmatch '^(y|yes)$') {
      Write-Host 'Cancelled.' -ForegroundColor Yellow
      exit 0
    }
  }

  # 4. Run NestCraft-only tests
  if (-not $SkipTests) {
    $hasLinker = $null -ne (Get-Command link.exe -ErrorAction SilentlyContinue)
    if ($hasLinker) {
      Invoke-Checked 'Running NestCraft tests' {
        cargo test -p nestcraft-core -p nestcraft
      }
    } else {
      $vcvars = Find-VcVars64
      if ($vcvars) {
        Invoke-Checked 'Running NestCraft tests (with Visual Studio MSVC environment)' {
          cmd /c "call `"$vcvars`" >nul && cargo test -p nestcraft-core -p nestcraft"
        }
      } else {
        Invoke-Checked 'Running NestCraft tests' {
          cargo test -p nestcraft-core -p nestcraft
        }
      }
    }
  }

  # 5. Build and package NestCraft executable locally (ONLY nestcraft, never solidcraft)
  Write-Step "Building & packaging NestCraft $resolved executable locally"
  $env:NESTCRAFT_VERSION = $resolved
  $env:DIST = $distDir
  & $packageScript -Version $resolved

  if ($LocalOnly) {
    Write-Host ''
    Write-Host "Done! Local NestCraft $resolved binaries are ready in:" -ForegroundColor Green
    Write-Host "  $distDir"
    Write-Host ''
    Get-ChildItem -Path $distDir -File | Sort-Object Name | ForEach-Object {
      $mb = [math]::Round($_.Length / 1MB, 2)
      Write-Host "  - $($_.Name) ($mb MB)"
    }
    Write-Host ''
    exit 0
  }

  # 6. Push branch & tag, then upload compiled executables directly to GitHub Release
  Invoke-Checked "Pushing branch '$branch' to GitHub" {
    git push origin $branch
  }

  if (-not $tagExists) {
    if ($notesTrimmed) {
      Invoke-Checked "Creating annotated tag '$tag'" {
        git tag -a $tag -m $notesTrimmed
      }
    } else {
      Invoke-Checked "Creating tag '$tag'" {
        git tag $tag
      }
    }
    Invoke-Checked "Pushing tag '$tag' to GitHub" {
      git push origin $tag
    }
  }

  $published = Publish-GitHubRelease `
    -OwnerRepo $ownerRepo `
    -Tag $tag `
    -ResolvedVersion $resolved `
    -ReleaseNotes $notesTrimmed `
    -DistDir $distDir `
    -Token $ghToken

  $finalReleaseUrl = if ($published.html_url) { $published.html_url } else { $releaseUrl }
  $portableUrl = "$repoWebUrl/releases/download/$tag/nestcraft-windows-x64-portable.zip"
  $exeUrl = "$repoWebUrl/releases/download/$tag/nestcraft-$resolved-windows-x64.exe"

  Write-Host ''
  Write-Host "Done! NestCraft $resolved executable is live on GitHub." -ForegroundColor Green
  Write-Host ''
  Write-Host "  Release page:       $finalReleaseUrl"
  Write-Host "  Portable ZIP:       $portableUrl"
  Write-Host "  Standalone EXE:     $exeUrl"
  Write-Host "  Local build folder: $distDir"
  Write-Host ''
  Write-Host 'Other Windows PCs running NestCraft will now see "Update to' $resolved'"' -ForegroundColor Cyan
  Write-Host 'and update the executable in one click — no source code or Rust needed.' -ForegroundColor Cyan
  Write-Host ''
} finally {
  Pop-Location
}

<#
.SYNOPSIS
  Publish a new NestCraft release to GitHub so other computers auto-update.

.DESCRIPTION
  Runs safety checks, optionally runs NestCraft tests, pushes the current branch
  and a `nestcraft-v<version>` tag to GitHub. Pushing the tag automatically
  triggers `.github/workflows/nestcraft-release.yml`, which compiles NestCraft
  for Windows x64 in the cloud and publishes a GitHub Release.

.EXAMPLE
  .\scripts\release.ps1
  Suggests the next patch version (or 0.1.0 for the first release) and asks to confirm.

.EXAMPLE
  .\scripts\release.ps1 0.1.0 -Notes "Initial NestCraft release with auto-updater"

.EXAMPLE
  .\scripts\release.ps1 -Bump minor -Notes "Added 3D nesting improvements"

.EXAMPLE
  .\scripts\release.ps1 -DryRun
  Shows what would happen without pushing anything to GitHub.
#>
[CmdletBinding()]
param(
  [Parameter(Position = 0)]
  [string] $Version = '',

  [ValidateSet('patch', 'minor', 'major')]
  [string] $Bump = 'patch',

  [string] $Notes = '',

  [switch] $SkipTests,
  [switch] $DryRun,
  [switch] $Yes
)

$ErrorActionPreference = 'Stop'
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

  # 1. Check working tree cleanliness
  $dirty = @(git status --porcelain)
  if ($dirty.Count -gt 0) {
    if ($DryRun) {
      Write-Warning "Working tree has $($dirty.Count) uncommitted change(s). A real release will stop here until you commit them."
    } else {
      Write-Host ''
      Write-Host 'You have uncommitted changes in your workspace:' -ForegroundColor Yellow
      git status -s
      Write-Host ''
      Write-Host 'Please commit your changes before releasing so GitHub builds the exact code you see:' -ForegroundColor Yellow
      Write-Host '  git add -A'
      Write-Host '  git commit -m "Describe your changes"'
      Write-Host '  .\scripts\release.ps1'
      exit 1
    }
  }

  # 2. Fetch existing tags from GitHub so version detection is up to date
  if ($DryRun) {
    Write-Step '[DRY RUN] Skipping git fetch origin --tags (using local tags)'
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
  if ($tagCheckCode -eq 0 -and $existing) {
    throw "Tag '$tag' already exists. Pick a newer version number (e.g. .\scripts\release.ps1 -Bump patch)."
  }

  $commitSummary = (git log -1 --format='%h %s').Trim()
  $latestLabel = if ($null -ne $latest) { $latest.Tag } else { '(none - first release)' }
  $notesTrimmed = $Notes.Trim()
  $notesLabel = if ($notesTrimmed) { $notesTrimmed } else { '(auto-generated by GitHub from commits)' }
  $actionsUrl = "$repoWebUrl/actions/workflows/nestcraft-release.yml"
  $releaseUrl = "$repoWebUrl/releases/tag/$tag"

  Write-Host ''
  Write-Host 'NestCraft Release Summary' -ForegroundColor Green
  Write-Host '-------------------------' -ForegroundColor Green
  Write-Host "  Branch:        $branch"
  Write-Host "  Commit:        $commitSummary"
  Write-Host "  Previous tag:  $latestLabel"
  Write-Host "  New version:   $resolved  (tag: $tag)"
  Write-Host "  Release notes: $notesLabel"
  Write-Host "  Run tests:     $(if ($SkipTests) { 'No (-SkipTests)' } else { 'Yes (cargo test -p nestcraft-core -p nestcraft)' })"
  Write-Host ''

  if ($DryRun) {
    Write-Host '[DRY RUN] Would execute:' -ForegroundColor Yellow
    if (-not $SkipTests) {
      Write-Host '  cargo test -p nestcraft-core -p nestcraft'
    }
    Write-Host "  git push origin $branch"
    if ($notesTrimmed) {
      Write-Host "  git tag -a $tag -m `"$notesTrimmed`""
    } else {
      Write-Host "  git tag $tag"
    }
    Write-Host "  git push origin $tag"
    Write-Host ''
    Write-Host "Build status URL: $actionsUrl"
    Write-Host "Release page URL: $releaseUrl"
    exit 0
  }

  if (-not $Yes) {
    $answer = Read-Host "Publish $tag to GitHub? [y/N]"
    if ($answer -notmatch '^(y|yes)$') {
      Write-Host 'Cancelled. Nothing was pushed.' -ForegroundColor Yellow
      exit 0
    }
  }

  if (-not $SkipTests) {
    $hasLinker = $null -ne (Get-Command link.exe -ErrorAction SilentlyContinue)
    if ($hasLinker) {
      Invoke-Checked 'Running NestCraft tests' {
        cargo test -p nestcraft-core -p nestcraft
      }
    } else {
      $vcvars = @(
        'C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat',
        'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat',
        'C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat',
        'C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat',
        'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat'
      ) | Where-Object { Test-Path $_ } | Select-Object -First 1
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

  Invoke-Checked "Pushing branch '$branch' to GitHub" {
    git push origin $branch
  }

  if ($notesTrimmed) {
    Invoke-Checked "Creating annotated tag '$tag'" {
      git tag -a $tag -m $notesTrimmed
    }
  } else {
    Invoke-Checked "Creating tag '$tag'" {
      git tag $tag
    }
  }

  Invoke-Checked "Pushing tag '$tag' to GitHub (triggers cloud build)" {
    git push origin $tag
  }

  Write-Host ''
  Write-Host "Done! Tag '$tag' is on GitHub." -ForegroundColor Green
  Write-Host ''
  Write-Host 'What happens next (automatic):' -ForegroundColor Cyan
  Write-Host '  1. GitHub Actions is now compiling NestCraft for Windows x64 (~5-15 min).'
  Write-Host "     Watch progress: $actionsUrl"
  Write-Host '  2. Once finished, the release will appear here:'
  Write-Host "     Release page:   $releaseUrl"
  Write-Host '  3. Other computers running NestCraft will automatically see "Update to' $resolved'"'
  Write-Host '     in the top bar and can update with one click.'
  Write-Host ''
} finally {
  Pop-Location
}

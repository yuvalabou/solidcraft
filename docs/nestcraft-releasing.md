# Releasing & Updating NestCraft

This guide explains how to publish a new version of NestCraft so every other Windows computer can update automatically in one click.

## How It Works (1-Minute Overview)

1. You run `.\scripts\release.ps1` on your development PC.
2. That script pushes your committed code and a version tag (like `nestcraft-v0.1.0`) to GitHub.
3. GitHub automatically starts a cloud Windows machine (`.github/workflows/nestcraft-release.yml`), runs tests, compiles `nestcraft.exe`, generates `SHA256SUMS.txt`, and publishes a public **GitHub Release**.
4. Other PCs running NestCraft check GitHub automatically when opened. When they see a newer `nestcraft-v*` release, the top-right button turns into **`Update to <version>`**. Clicking it downloads, verifies, swaps `nestcraft.exe` in place, and restarts.

---

## Publishing an Update (Your Routine Every Time)

### Step 1: Commit your changes
Make sure all your code changes are committed to Git (the release script will stop and remind you if anything is uncommitted):

```powershell
git add -A
git commit -m "Describe what you changed"
```

### Step 2: Run the release script

```powershell
# Recommended: auto-picks the next version (0.1.0 -> 0.1.1 -> 0.1.2) and asks to confirm
.\scripts\release.ps1

# With custom release notes (these appear inside the Update popup on other PCs)
.\scripts\release.ps1 -Notes "Added machine ping indicators and fixed AMT BLAST pricing"

# Pick a specific version number
.\scripts\release.ps1 0.2.0 -Notes "Major nesting speed improvement"

# Bump minor (0.1.2 -> 0.2.0) or major (0.1.2 -> 1.0.0)
.\scripts\release.ps1 -Bump minor

# Preview without pushing anything to GitHub
.\scripts\release.ps1 -DryRun
```

### Step 3: Wait for the cloud build (~5–15 minutes)
The script prints two clickable links:
- **Build status (GitHub Actions)**: `https://github.com/yuvalabou/solidcraft/actions/workflows/nestcraft-release.yml`
  - Yellow spinning dot = building.
  - Green checkmark = published and live!
  - Red X = build or test failed (click the run to see why).
- **Release page**: `https://github.com/yuvalabou/solidcraft/releases`

---

## Setting Up Other Computers (One-Time Only)

The **very first time** you put NestCraft on a shop-floor PC:

1. Open `https://github.com/yuvalabou/solidcraft/releases` on that PC.
2. Under the latest **NestCraft** release, download **`nestcraft-windows-x64-portable.zip`**.
3. Unzip it into a normal writable folder like **`C:\NestCraft\`** (or `Desktop\NestCraft\`).
   - **Important**: Avoid `C:\Program Files\` because Windows requires administrator permission to replace `.exe` files there, which blocks one-click self-updates.
4. Optionally right-click `nestcraft.exe` → **Send to → Desktop (create shortcut)** or pin it to the taskbar.

From that point on, you never need to visit GitHub on that PC again.

### How Updates Appear on Other Computers
- Every time NestCraft opens, it checks GitHub in the background.
- When a newer version is available, the top-bar button changes from **`Updates`** to **`Update to <version>`**.
- Click **`Update to <version>`** → **`Update now`** → wait a few seconds → **`Restart now`**.
- You can also click **`Updates`** at any time to check manually.

---

## Troubleshooting

- **"Windows protected your PC" (SmartScreen blue popup) on first download**:
  Because the executable is not code-signed with a paid certificate, Windows may warn on first run. Click **More info → Run anyway**.
- **"I released a broken version — how do I fix it?"**:
  Never try to reuse an old tag number. Just fix the bug, commit, and run `.\scripts\release.ps1` again to publish the next patch version (e.g. `0.1.2`). All PCs will automatically upgrade to the fixed version.
- **"Why does my dev build (`cargo run`) not show 'Update now'?"**:
  Development builds intentionally show **Open Release Page** instead of **Update now** so they don't overwrite your local `target/` folder. Only packaged builds from GitHub Releases perform one-click self-updates.

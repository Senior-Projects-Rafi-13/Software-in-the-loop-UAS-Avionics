# One-time setup so the SIL can fly the REAL PX4 flight software on Windows.
# PX4 SITL only runs on Linux, so this installs Ubuntu 22.04 in WSL2 and builds
# PX4 v1.15.4 there. After that, `py run_sim.py` in the SIL folder hands each
# PX4 run to WSL automatically.
#
# Run in PowerShell from the SIL folder:
#   powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
# Takes 20-40 min the first time (mostly the PX4 build). Safe to run again.
param([string]$Distro = "Ubuntu-22.04")
$ErrorActionPreference = "Stop"
$Sil = Split-Path -Parent $PSScriptRoot

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
    Write-Host "WSL is not installed. In an ADMINISTRATOR PowerShell run:" -ForegroundColor Yellow
    Write-Host "    wsl --install -d $Distro"
    Write-Host "then restart Windows, create the Ubuntu user name/password when asked, and run this script again."
    exit 1
}

$installed = ((wsl.exe -l -q) -replace "`0", "") | ForEach-Object { $_.Trim() } | Where-Object { $_ }
if ($installed -notcontains $Distro) {
    Write-Host "==> installing $Distro in WSL (a window asks for a new Ubuntu user name and password)"
    wsl.exe --install -d $Distro
    Write-Host ""
    Write-Host "When Ubuntu has finished (user created), run this script again." -ForegroundColor Yellow
    exit 0
}

Write-Host "==> setting up PX4 inside $Distro (asks for your Ubuntu password for apt)"
# Windows editors / git can turn the shell scripts' line endings into CRLF, which bash rejects
wsl.exe -d $Distro --cd "$Sil" --exec bash -c "sed -i 's/\r$//' scripts/*.sh"
wsl.exe -d $Distro --cd "$Sil" --exec bash scripts/setup_ubuntu.sh
if ($LASTEXITCODE -ne 0) { Write-Host "Ubuntu setup failed - see the messages above." -ForegroundColor Red; exit 1 }

# Tell run_sim.py which WSL distro has PX4
$cfg = Join-Path $Sil "config\sil_config.yaml"
$lines = (Get-Content $cfg) -replace '^(\s*wsl_distro:\s*)"[^"]*"', "`$1`"$Distro`""
[IO.File]::WriteAllLines($cfg, $lines, (New-Object System.Text.UTF8Encoding($false)))   # no BOM
Write-Host ""
Write-Host "Done. Run the standard SIL (real PX4):   py run_sim.py" -ForegroundColor Green

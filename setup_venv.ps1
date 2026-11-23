# setup_venv.ps1 -- point the shared .venv at THIS computer's Python 3.12 (x64).
#
# .venv is checked into git on purpose (patched Orbbec DLLs inside), but its
# pyvenv.cfg holds an absolute path to the base Python, which differs between
# computers. So pyvenv.cfg is NOT in git: this script writes it per machine.
# Rawshan.cmd runs it automatically when .venv can't start.
#
# Usage:  powershell -ExecutionPolicy Bypass -File setup_venv.ps1 [-PythonHome C:\Python312] [-Force]
# Needs:  Python 3.12 x64 (win-amd64), e.g. python-3.12.10-amd64.exe from python.org.
#         Works on ARM64 Windows too (x64 emulation).
param(
    [string]$PythonHome = "",
    [switch]$Force
)
$ErrorActionPreference = "Stop"

$repo = Split-Path -Parent $MyInvocation.MyCommand.Path
$venv = Join-Path $repo ".venv"
$cfg = Join-Path $venv "pyvenv.cfg"
$venvPython = Join-Path $venv "Scripts\python.exe"

function Test-Python312x64([string]$dir) {
    if (-not $dir) { return $false }
    $exe = Join-Path $dir "python.exe"
    if (-not (Test-Path -LiteralPath $exe)) { return $false }
    try {
        $out = & $exe -c "import sys, sysconfig; print('%d.%d %s' % (sys.version_info[0], sys.version_info[1], sysconfig.get_platform()))" 2>$null
        return ("$out".Trim() -eq "3.12 win-amd64")
    } catch {
        return $false
    }
}

function Read-CfgHome {
    if (-not (Test-Path -LiteralPath $cfg)) { return "" }
    foreach ($line in Get-Content -LiteralPath $cfg) {
        if ($line -match '^\s*home\s*=\s*"?(.*?)"?\s*$') { return $Matches[1] }
    }
    return ""
}

if (-not (Test-Path -LiteralPath $venvPython)) {
    Write-Host "[!] $venvPython not found - the repository is incomplete."
    exit 1
}

# Already fine? Then do nothing (unless -Force).
$current = Read-CfgHome
if (-not $Force -and -not $PythonHome -and (Test-Python312x64 $current)) {
    Write-Host ".venv already uses $current - nothing to do."
    exit 0
}

# Where Python 3.12 x64 may live: explicit argument, env var, registry (PEP 514), usual folders.
$candidates = New-Object System.Collections.Generic.List[string]
if ($PythonHome) { $candidates.Add($PythonHome) }
if ($env:RAWSHAN_PYTHON_HOME) { $candidates.Add($env:RAWSHAN_PYTHON_HOME) }
foreach ($root in @("HKCU:\SOFTWARE\Python\PythonCore\3.12\InstallPath",
                    "HKLM:\SOFTWARE\Python\PythonCore\3.12\InstallPath")) {
    try {
        $p = (Get-ItemProperty -LiteralPath $root -ErrorAction Stop).'(default)'
        if ($p) { $candidates.Add($p.TrimEnd('\')) }
    } catch { }
}
$candidates.Add("C:\Python312")
if ($env:LOCALAPPDATA) { $candidates.Add((Join-Path $env:LOCALAPPDATA "Programs\Python\Python312")) }
if ($env:ProgramFiles) { $candidates.Add((Join-Path $env:ProgramFiles "Python312")) }

$found = ""
foreach ($c in $candidates) {
    if (Test-Python312x64 $c) { $found = (Resolve-Path -LiteralPath $c).Path.TrimEnd('\'); break }
}
if (-not $found) {
    Write-Host "[!] Python 3.12 x64 not found. Checked:"
    $candidates | ForEach-Object { Write-Host "      $_" }
    Write-Host "    Install python-3.12.10-amd64.exe from python.org (64-bit, NOT ARM64),"
    Write-Host "    or run:  setup_venv.ps1 -PythonHome <folder with python.exe>"
    exit 1
}

$exe = Join-Path $found "python.exe"
$ver = ("" + (& $exe -c "import platform; print(platform.python_version())")).Trim()
$lines = @(
    "home = $found",
    "include-system-site-packages = false",
    "version = $ver",
    "executable = $exe",
    "command = $exe -m venv $venv"
)
[System.IO.File]::WriteAllLines($cfg, $lines)   # UTF-8 without BOM, as venv writes it

& $venvPython -c "import sys; assert sys.prefix != sys.base_prefix" 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[!] Wrote $cfg, but .venv still does not start."
    exit 1
}
Write-Host ".venv now uses Python $ver at $found"
exit 0

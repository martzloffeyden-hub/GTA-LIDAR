param([string]$GameDir = $env:GTAV_DIR, [string]$From)
$ErrorActionPreference = 'Stop'
# Installs LiDAR V into <GTA V>\scripts : LidarV.dll, LidarV.ini (an existing, tuned INI is kept) and LidarV\LidarCore.native.
# No game file is modified. -From: folder holding the three files (default: build\ after scripts\build.ps1, or an unzipped release).
$root = Split-Path $PSScriptRoot -Parent
if (!$GameDir) { throw 'Pass -GameDir "<GTA V folder>" or set GTAV_DIR.' }
if (!$From) { $From = Join-Path $root 'build'; if (!(Test-Path (Join-Path $From 'LidarV.dll'))) { $From = $root } }   # repo build, else unzipped release
if (Get-Process GTA5 -ErrorAction SilentlyContinue) { throw 'Close GTA V first.' }
$report = Join-Path $From 'BUILD_REPORT.txt'
if ((Test-Path $report) -and !((Get-Content $report) -contains 'BUILD_OK')) { throw 'Last build failed: run scripts\build.ps1 again.' }
$scripts = Join-Path $GameDir 'scripts'
New-Item -ItemType Directory -Force (Join-Path $scripts 'LidarV') | Out-Null
foreach ($f in @(@{ s = 'LidarV.dll'; d = 'LidarV.dll' }, @{ s = 'LidarV.ini'; d = 'LidarV.ini' }, @{ s = 'LidarCore.native'; d = 'LidarV\LidarCore.native' })) {
  $dest = Join-Path $scripts $f.d
  if ($f.d -like '*.ini' -and (Test-Path $dest)) { "KEEP   $($f.d) (your settings)"; continue }
  Copy-Item (Join-Path $From $f.s) $dest -Force
  "COPY   $($f.d)"
}
'INSTALL_OK'

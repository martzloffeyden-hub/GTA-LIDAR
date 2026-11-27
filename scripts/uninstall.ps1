param([string]$GameDir = $env:GTAV_DIR)
$ErrorActionPreference = 'Stop'
# Removes LiDAR V (it never modifies any other game file). Recorded captures are MOVED to <repo>\captures_saved, never deleted.
$root = Split-Path $PSScriptRoot -Parent
if (!$GameDir) { throw 'Pass -GameDir "<GTA V folder>" or set GTAV_DIR.' }
if (Get-Process GTA5 -ErrorAction SilentlyContinue) { throw 'Close GTA V first.' }
$scripts = Join-Path $GameDir 'scripts'
foreach ($f in 'LidarV.dll', 'LidarV.ini', 'LidarV.log') {
  $p = Join-Path $scripts $f
  if (Test-Path $p) { Remove-Item $p -Force; "REMOVED $f" }
}
$dir = Join-Path $scripts 'LidarV'
if (Test-Path (Join-Path $dir 'Captures')) {
  $keep = Join-Path $root ('captures_saved\' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
  New-Item -ItemType Directory -Force $keep | Out-Null
  Move-Item (Join-Path $dir 'Captures\*') $keep -Force
  "CAPTURES MOVED to $keep"
}
if (Test-Path $dir) { Remove-Item $dir -Recurse -Force; 'REMOVED scripts\LidarV' }
'UNINSTALL_OK'

param([string]$GameDir = $env:GTAV_DIR, [string]$ShvdnEnhancedDir)
$ErrorActionPreference = 'Stop'
# Builds LiDAR V and runs both test benches:
#   1) native core   native/LidarCore.cpp -> build/LidarCore.native   (MinGW-w64 g++, -Wall -Wextra, zero warnings)
#   2) SHVDN3 script src/*.cs             -> build/LidarV.dll          (csc, /warn:4, zero warnings)
#   3) physics bench tests/LidarTests     (53 checks of the sensor model against datasheets and physics)
#   4) GPU bench     tests/RenderTest     (10 checks on a real Direct3D 11 device, pixels read back)
#      D3D12 bench   tests/RenderTest12   (GTA V Enhanced path: real D3D12 device and flip swap chain, pixels read back)
# -ShvdnEnhancedDir: folder with ScriptHookVDotNet Enhanced's ScriptHookVDotNet3.dll + .asi, to compile-check the mod against it.
# GameDir must contain ScriptHookVDotNet3.dll, ScriptHookVDotNet.asi and scripts\LemonUI.SHVDN3.dll (compile-time references only).
$root = Split-Path $PSScriptRoot -Parent
if (!$GameDir) { throw 'Pass -GameDir "<GTA V folder>" or set GTAV_DIR.' }
$csc = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$gpp = (Get-Command g++ -ErrorAction SilentlyContinue).Source
if (!$gpp) { $gpp = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Directory -Filter 'BrechtSanders.WinLibs*' -ErrorAction SilentlyContinue | ForEach-Object { Join-Path $_.FullName 'mingw64\bin\g++.exe' } | Where-Object { Test-Path $_ } | Select-Object -First 1 }
$api = Join-Path $GameDir 'ScriptHookVDotNet3.dll'
$shvdn = Join-Path $GameDir 'ScriptHookVDotNet.asi'
$lemon = Join-Path $GameDir 'scripts\LemonUI.SHVDN3.dll'
$report = New-Object System.Collections.Generic.List[string]
function Fail($m) { throw $m }
function NoWarn($o, $pattern, $what) { if (@($o | Where-Object { "$_" -match $pattern }).Count -gt 0) { Fail "$what produced warnings" } }
try {
  foreach ($f in $csc, $api, $shvdn, $lemon) { if (!(Test-Path $f)) { Fail "Not found: $f" } }
  if (!$gpp) { Fail 'g++ not found: winget install BrechtSanders.WinLibs.POSIX.UCRT' }
  $out = Join-Path $root 'build'; New-Item -ItemType Directory -Force $out | Out-Null

  # 1) native core (static runtime: no MinGW DLL to ship)
  $native = Join-Path $out 'LidarCore.dll'
  $o = & $gpp -std=c++17 -O2 -Wall -Wextra -shared -static -static-libgcc -static-libstdc++ -o $native (Join-Path $root 'native\LidarCore.cpp') 2>&1
  foreach ($l in $o) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'C++ build failed' }
  NoWarn $o 'warning' 'C++ build'
  Copy-Item $native (Join-Path $out 'LidarCore.native') -Force   # .native: SHVDN loads every *.dll found under scripts\
  $report.Add('NATIVE_COMPILED_WITH_ZERO_WARNINGS')

  # 2) SHVDN script (x64: references the mixed-mode ScriptHookVDotNet assembly for SHVDN.IScriptTask)
  $shvRef = Join-Path $out 'ScriptHookVDotNet.dll'
  Copy-Item $shvdn $shvRef -Force
  $dll = Join-Path $out 'LidarV.dll'
  $src = @(Get-ChildItem (Join-Path $root 'src') -Filter *.cs | ForEach-Object { $_.FullName })
  $o = & $csc /nologo /optimize+ /warn:4 /unsafe /platform:x64 /target:library /r:System.dll /r:System.Core.dll /r:System.Drawing.dll /r:System.Windows.Forms.dll "/r:$api" "/r:$shvRef" "/r:$lemon" "/out:$dll" $src 2>&1
  foreach ($l in $o) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'C# build failed' }
  NoWarn $o 'warning CS' 'C# build'
  Remove-Item $shvRef -Force
  $report.Add('DLL_COMPILED_WITH_ZERO_WARNINGS')

  # 3) physics bench (pure C#, no game needed)
  $t1 = Join-Path $out 'LidarTests.exe'
  $o = & $csc /nologo /optimize+ /warn:4 /target:exe "/out:$t1" (Join-Path $root 'src\LidarRules.cs') (Join-Path $root 'tests\LidarTests.cs') 2>&1
  foreach ($l in $o) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'Physics bench build failed' }
  NoWarn $o 'warning CS' 'Physics bench'
  $r = & $t1 2>&1; foreach ($l in $r) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'Physics bench failed' }

  # 4) GPU bench (real Direct3D 11 device, same code path as in game)
  $t2 = Join-Path $out 'RenderTest.exe'
  $o = & $csc /nologo /optimize+ /warn:4 /unsafe /platform:x64 /target:exe "/out:$t2" (Join-Path $root 'src\LidarRules.cs') (Join-Path $root 'src\CoreInterop.cs') (Join-Path $root 'tests\RenderTest.cs') 2>&1
  foreach ($l in $o) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'GPU bench build failed' }
  NoWarn $o 'warning CS' 'GPU bench'
  $r = & $t2 $native 2>&1; foreach ($l in $r) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'GPU bench failed' }

  # 4b) D3D12 bench (GTA V Enhanced path): real D3D12 device + flip swap chain driving the same present callback
  $t3 = Join-Path $out 'RenderTest12.exe'
  $o = & $gpp -std=c++17 -O2 -Wall -Wextra -static -o $t3 (Join-Path $root 'tests\RenderTest12.cpp') 2>&1
  foreach ($l in $o) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'D3D12 bench build failed' }
  NoWarn $o 'warning' 'D3D12 bench'
  $r = & $t3 $native 2>&1; foreach ($l in $r) { $report.Add([string]$l) }
  if ($LASTEXITCODE -ne 0) { Fail 'D3D12 bench failed' }

  # 4c) optional: compile the mod against ScriptHookVDotNet Enhanced (proves every managed API it uses exists there)
  if ($ShvdnEnhancedDir) {
    $eApi = Join-Path $ShvdnEnhancedDir 'ScriptHookVDotNet3.dll'; $eAsi = Join-Path $ShvdnEnhancedDir 'ScriptHookVDotNet.asi'
    foreach ($f in $eApi, $eAsi) { if (!(Test-Path $f)) { Fail "Not found: $f" } }
    $eRef = Join-Path $out 'enh\ScriptHookVDotNet.dll'; New-Item -ItemType Directory -Force (Split-Path $eRef) | Out-Null; Copy-Item $eAsi $eRef -Force
    $o = & $csc /nologo /warn:4 /unsafe /platform:x64 /target:library /r:System.dll /r:System.Core.dll /r:System.Drawing.dll /r:System.Windows.Forms.dll "/r:$eApi" "/r:$eRef" "/r:$lemon" ("/out:" + (Join-Path $out 'enh\LidarV_vs_SHVDN_Enhanced.dll')) $src 2>&1
    foreach ($l in $o) { $report.Add([string]$l) }
    if ($LASTEXITCODE -ne 0) { Fail 'Mod does not compile against ScriptHookVDotNet Enhanced' }
    $report.Add('SHVDN_ENHANCED_API_OK ' + (Get-Item $eApi).VersionInfo.FileVersion)
  }

  # 5) reflection check: the script type derives from GTA.Script
  [void][Reflection.Assembly]::LoadFrom($api)
  [void][Reflection.Assembly]::LoadFrom($lemon)
  $t = ([Reflection.Assembly]::LoadFrom($dll)).GetType('LidarV.LidarScript')
  if (!$t -or $t.BaseType.FullName -ne 'GTA.Script') { Fail 'Reflection check failed' }
  $report.Add('REFLECTION_OK')
  Copy-Item (Join-Path $root 'LidarV.ini') (Join-Path $out 'LidarV.ini') -Force
  $report.Add('DLL_SHA256 ' + (Get-FileHash $dll -Algorithm SHA256).Hash)
  $report.Add('NATIVE_SHA256 ' + (Get-FileHash $native -Algorithm SHA256).Hash)
  $report.Add('BUILD_OK')
  $report | Set-Content (Join-Path $out 'BUILD_REPORT.txt') -Encoding UTF8
  $report | Select-Object -Last 12
  exit 0
} catch {
  $report.Add('FAIL ' + $_)
  New-Item -ItemType Directory -Force (Join-Path $root 'build') | Out-Null
  $report | Set-Content (Join-Path $root 'build\BUILD_REPORT.txt') -Encoding UTF8
  $report | Select-Object -Last 40
  exit 1
}

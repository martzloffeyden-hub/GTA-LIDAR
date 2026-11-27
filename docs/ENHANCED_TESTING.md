# Testing the GTA V Enhanced build

> [!WARNING]
> The Enhanced (DirectX 12) build is **experimental and has never run inside GTA V Enhanced**: the author's PC cannot run
> Enhanced. Everything that can be validated without the game has been (see below). Your test closes the gap.
> Legacy players should keep the stable release.

**Download:** [LiDAR V 1.2.0-enhanced-exp.1 (pre-release)](https://github.com/martzloffeyden-hub/GTA-LIDAR/releases/tag/v1.2.0-enhanced-exp.1)
· **Report:** [Enhanced test report form](https://github.com/martzloffeyden-hub/GTA-LIDAR/issues/new?template=enhanced_test_report.yml)

## What changed for Enhanced

Enhanced presents with Direct3D 12, while the mod's renderer is Direct3D 11. The experimental native core detects a D3D12 swap
chain, finds the game's direct command queue (by observing `ExecuteCommandLists`), builds a **D3D11On12** device on that queue and
runs the unchanged renderer on the game's back buffer. The Legacy (D3D11) path is untouched. The managed side now only uses
ScriptHookVDotNet APIs that exist in both the Legacy nightly and **ScriptHookVDotNet Enhanced**.

## What is already validated without the game

| Check | How | Result |
|---|---|---|
| D3D12 rendering path | `tests/RenderTest12`: real D3D12 device, flip-model swap chain, the mod's present callback driven exactly like ScriptHookV, pixels read back | 17/17, pixel-identical to the D3D11 bench |
| Game's queue discovery | same bench: hook installed on frame 1, queue found on frame 2 | 1 queue found, D3D11On12 created on it |
| Window resize / alt-tab / fullscreen switch | `ResizeBuffers` called right after a LiDAR V frame | succeeds: no reference kept on the game's buffers |
| HDR back buffers | R10G10B10A2 (HDR10) and R16G16B16A16_FLOAT (scRGB) | points drawn, no error |
| Stability | 300-frame soak | 0 errors, 0 MB growth, 0.02 ms CPU per frame |
| Shutdown / script reload | `lc_shutdown` then present | device released, buffers resizable, device never removed |
| Managed API | the mod is compiled against ScriptHookVDotNet Enhanced v1.1.0.6 (`build.ps1 -ShvdnEnhancedDir`) | compiles; this check found and fixed a crash (`Prop.Create` missing in Enhanced) |
| Assembly loading | SHVDN Enhanced's resolver maps `ScriptHookVDotNet` ≥ 2.10 to the loaded core | reference resolves |
| Legacy non-regression | 53 physics checks + 10 D3D11 GPU checks | all pass |

**Still unknown, only a real game can tell:** whether ScriptHookV's present callback fires on Enhanced, whether RAGE uses a single
direct queue, the back-buffer state at that moment, LemonUI on SHVDN Enhanced, frame generation (DLSS/FSR) and HDR colour output,
and the real frame cost.

## Setup

1. GTA V **Enhanced**, story mode. As for any script mod, follow ScriptHookV's instructions for Enhanced (BattlEye must not be active for story-mode mods).
2. Latest [ScriptHookV](http://www.dev-c.com/gtav/scripthookv/) for your Enhanced build.
3. [ScriptHookVDotNet Enhanced](https://github.com/Chiheb-Bacha/scripthookvdotnetenhanced/releases) (tested against v1.1.0.6; use the `.asi` and `.dll` from the same release).
4. [LemonUI](https://github.com/LemonUIbyLemon/LemonUI/releases) for SHVDN3.
5. The experimental zip: right-click → Properties → *Unblock*, then drop its `scripts` folder into the game folder.

## 10-minute protocol

Do the steps in order and note the result of each one in the report form.

| # | Do | Expected |
|---|---|---|
| 1 | Load story mode | no crash at load |
| 2 | <kbd>Ctrl</kbd>+<kbd>Alt</kbd>+<kbd>I</kbd> on foot | notifications *LiDAR V on* and *Experimental build* |
| 3 | Look at the ground | points appear within 2 s, HUD panel at the top left |
| 4 | Get in a car, drive 30 s | puck on the roof, points follow the car, no flicker |
| 5 | <kbd>Ctrl</kbd>+<kbd>Alt</kbd>+<kbd>O</kbd> → View → *Overlay* | points drawn over the game image, menu readable |
| 6 | Sensor → *Livox Mid-40* | rosette fills in |
| 7 | Change the resolution or toggle fullscreen/windowed **with the sensor on**, then alt-tab | no crash, points come back |
| 8 | Persistence → *Mapping*, drive 1 min | the map accumulates |
| 9 | *Record*, drive 30 s, *Record* again | files in `scripts\LidarV\Captures` |
| 10 | <kbd>Ctrl</kbd>+<kbd>Alt</kbd>+<kbd>U</kbd> | snapshot `.ply` written |
| 11 | Menu → *Diagnostic report* | `scripts\LidarV\diagnostic_*.txt` written |

Then open the [Enhanced test report](https://github.com/martzloffeyden-hub/GTA-LIDAR/issues/new?template=enhanced_test_report.yml),
tick what worked, paste the diagnostic report and add a screenshot.

## If something goes wrong

The mod writes a diagnostic report **by itself** when it hits an error, and when the sensor has been on for 10 s without a single
frame drawn. The notification gives the file name; attach it to the issue.

| Symptom | What the report will show |
|---|---|
| Nothing drawn, no error | `Frames drawn: 0`. `Present path: not initialised` means the present callback never fired (ScriptHookV side); `D3D12 direct queues: 0` means no queue was seen |
| Notification *needs ScriptHookVDotNet…* | the installed SHVDN lacks the API the mod needs |
| Crash | send `ScriptHookV.log`, `ScriptHookVDotNet.log` and `scripts\LidarV.log` from the game folder |

**Privacy:** the report contains versions, GPU name, settings and the end of `LidarV.log`. Your Windows user name and profile path
are replaced by placeholders, but read the file before posting it.

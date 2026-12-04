<p align="center">
  <img src="docs/media/hero.jpg" alt="LiDAR V - 9 million real points exported by the mod, rendered with eye-dome lighting" width="100%">
</p>

<p align="center">
  <a href="https://github.com/martzloffeyden-hub/GTA-LIDAR/releases/latest"><img alt="Download" src="https://img.shields.io/github/v/release/martzloffeyden-hub/GTA-LIDAR?style=for-the-badge&label=download&color=FFC24D&labelColor=0B1220"></a>
  <a href="https://martzloffeyden-hub.github.io/GTA-LIDAR/"><img alt="Live 3D viewer" src="https://img.shields.io/badge/live-3D%20viewer-00D2E6?style=for-the-badge&labelColor=0B1220"></a>
  <img alt="Tests" src="https://img.shields.io/badge/tests-63%20%2F%2063-7CFFB2?style=for-the-badge&labelColor=0B1220">
  <img alt="Warnings" src="https://img.shields.io/badge/warnings-0-7CFFB2?style=for-the-badge&labelColor=0B1220">
  <img alt="Stack" src="https://img.shields.io/badge/C%23%20%C2%B7%20C%2B%2B17%20%C2%B7%20D3D11-E8F1FF?style=for-the-badge&labelColor=0B1220">
  <a href="LICENSE"><img alt="License MIT" src="https://img.shields.io/badge/license-MIT-E8F1FF?style=for-the-badge&labelColor=0B1220"></a>
</p>

<p align="center">
  <b><a href="https://martzloffeyden-hub.github.io/GTA-LIDAR/">Open the live viewer</a></b> ·
  <a href="docs/PHYSICS.md">Physics</a> ·
  <a href="docs/ARCHITECTURE.md">Architecture</a> ·
  <a href="docs/DATA_FORMATS.md">Data formats</a> ·
  <a href="https://github.com/martzloffeyden-hub/GTA-LIDAR/releases/latest">Download</a> ·
  <a href="README.fr.md">Français</a>
</p>

---

**Research behind the mod:** the sensor model, the collision evidence and the offline benchmarks live in [RAGE-LiDAR-Lab](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab), where each number ships with a fixture and a test.

**LiDAR V** turns Grand Theft Auto V into a LiDAR test range. Seven industrial sensors - from the Velodyne VLP-16 to a
Livox rosette, a 1550 nm FMCW unit and a survey-grade terrestrial scanner - are simulated **shot by shot** against the game's
collision world, with a physically-based link budget, NIR material reflectance, sun, fog, rain and snow, multi-echo and the
sensor artefacts engineers actually fight with. The result is rendered live on the GPU inside the game and recorded in the
formats real drivers write: **PCD sweeps, a PLY map and a TUM trajectory**.

The image above is not a screenshot. It is 9,043,051 points of a 14.1-million-point map the mod exported during a 77-minute
drive, rendered offline by [`tools/figures/render_figures.py`](tools/figures/render_figures.py) with no retouching.

<p align="center"><img src="docs/media/orbit.gif" alt="Orbit around the exported point cloud" width="80%"></p>

## Try it in your own game

<table>
<tr><td>

**1. Get the three usual script-mod dependencies** (GTA V Legacy, story mode, DirectX 11):

| | Version | |
|---|---|---|
| ScriptHookV | matching your game build | [dev-c.com](http://www.dev-c.com/gtav/scripthookv/) |
| ScriptHookVDotNet 3 | **v3.7.0 nightly** (tested nightly.188) | [nightly releases](https://github.com/scripthookvdotnet/scripthookvdotnet-nightly/releases) |
| LemonUI (SHVDN3) | 2.x (tested 2.2) | [releases](https://github.com/LemonUIbyLemon/LemonUI/releases) |

**2. [Download LiDAR V](https://github.com/martzloffeyden-hub/GTA-LIDAR/releases/latest)**, right-click the zip → *Properties* → *Unblock*,
then drop its `scripts` folder into your GTA V folder.

**3. Press <kbd>Ctrl</kbd>+<kbd>Alt</kbd>+<kbd>I</kbd>** in story mode. Menu: <kbd>Ctrl</kbd>+<kbd>Alt</kbd>+<kbd>O</kbd>.

</td></tr>
</table>

**Your first two minutes:** get in a car and turn it on (a VLP-16 appears on the roof) · switch to the Livox Mid-40 and watch the
rosette fill in · set *Persistence → Mapping* and drive: you are building a 3D map · make it rain or fog with any trainer and colour
by *Echo type* · hit *Record*, then drop the `.ply` into the [web viewer](https://martzloffeyden-hub.github.io/GTA-LIDAR/).

> [!TIP]
> **Playing GTA V Enhanced?** You already own Legacy too: Rockstar gives every PC owner of GTA V, including new Enhanced buyers,
> both editions. Launch **Grand Theft Auto V Legacy** from Steam, Epic or the Rockstar Launcher - it is where the script-mod
> ecosystem (ScriptHookVDotNet, LSPDFR...) lives.
>
> **Want to run it on Enhanced itself?** An [experimental DirectX 12 build](https://github.com/martzloffeyden-hub/GTA-LIDAR/releases/tag/v1.2.0-enhanced-exp.1)
> exists. It passes every check that can run without the game, but nobody has run it in Enhanced yet:
> **[testers wanted](docs/ENHANCED_TESTING.md)** (10-minute protocol, built-in diagnostic report).
>
> The release also brings a **diagnostic report** (Ctrl+Alt+O > *Diagnostic report*) that collects everything a bug report needs.

Troubleshooting and uninstall: [`docs/INSTALL.txt`](docs/INSTALL.txt) (also inside the zip). The old SHVDN 3.6.0 stable build is not
supported; the mod tells you in game if SHVDN is too old.

## At a glance

| | |
|---|---|
| **Sensors** | Velodyne VLP-16 · HDL-32E · HDL-64E S2 · Ouster OS1-128 · Livox Mid-40 · FMCW 4D (1550 nm) · terrestrial laser scanner |
| **Physics** | 1/R² link budget calibrated on datasheets · 39 NIR material classes at 865/903/905/1550 nm · Lambert + specular + retro-reflection · solar background · Kim aerosol model, rain, snow, fog backscatter · glass and foliage pass-through · echo merging, Strongest/Last/First/Dual · mixed pixels · blooming · range noise, walk, 2 mm quantisation · per-unit calibration · motion distortion · Doppler |
| **Engine** | C# (ScriptHookVDotNet 3) + C++17 native core · batched RAGE shape tests through the ScriptHookV invoker · Direct3D 11 renderer in the present callback with fully isolated device state · hot-reloadable native module |
| **Output** | PCD v0.7 per sweep (sensor frame, `ring`, per-shot `time`) · binary PLY map · TUM trajectory · per-point ground-truth echo cause |
| **Quality** | 53 physics checks + 10 GPU checks on every build · zero compiler warnings (`-Wall -Wextra`, `/warn:4`) · 18-step in-game benchmark with GPU screenshots |

## Seven sensors, one physics model

Each profile reproduces the real firing table and timing: interleaved VLP-16 firing order (55.296 µs cycle, 289,352 shots/s),
HDL-64E two-block layout with per-laser azimuth corrections, staggered OS1 columns, the non-repetitive Risley-prism rosette of the
Livox, a coherent FMCW raster that measures radial velocity, and a tripod dome scan.

<p align="center"><img src="docs/media/scan_patterns.png" alt="Scan pattern atlas generated by the shipped model" width="100%"></p>

| Sensor | Reproduced | Checked against |
|---|---|---|
| Velodyne VLP-16 | 16 lasers ±15°, real interleaved order, 0.2° at 10 Hz, dual return | 289,350 shots/s, 0.1991° azimuth step |
| Velodyne HDL-32E | 32 lasers −30.67°/+10.67°, 1.152 µs between shots, dual return | 10 % target at 45 m → Pd 0.90 |
| Velodyne HDL-64E S2 | 64 lasers in two blocks, per-laser azimuth corrections (KITTI style) | 80 % target → 120 m |
| Ouster OS1-128 Rev 7 | 128 channels ±22.5°, staggered columns, 865 nm | 90 m at 10 % under 100 klx; longer at night |
| Livox Mid-40 | non-repetitive rosette, 38.4° disk | coverage 18/68/94 % at 0.1/0.5/1 s (datasheet 20/68/93 %), 127/254 m at 20/80 % (datasheet 130/260 m) |
| FMCW 4D 1550 nm | radial velocity per point, coherent detection immune to the sun | 10.000 m/s measured on a 10 m/s car |
| Terrestrial scanner | 360° × (−55°…+90°) dome on a tripod, millimetre noise, automatic PLY export | full dome, 13,140 shots at 2° |

## Physics you can see

| What you see in game | Why |
|---|---|
| Black cars almost vanish at an angle, except a bright glint head-on | car paint is dark in the NIR; the clear coat has a narrow specular lobe |
| Plates and road signs saturate at 255 with a halo | retro-reflectors return orders of magnitude more light, the detector blooms |
| The beam goes through windows and hits the interior | glass transmits ~85 %; reflection only near normal incidence; dual return keeps both |
| Holes in the cloud in front of the car when it rains | wet asphalt turns into a mirror at grazing incidence |
| A "wall" of points around the sensor in fog | aerosol backscatter peaks a few metres from the aperture |
| Fresh snow glows at 905 nm and turns black at 1550 nm | ice absorbs strongly at 1550 nm |
| Range shrinks at noon, phantom points when facing the sun | solar photons raise the detection threshold and can trigger it |
| Ghost points between a pole and the wall behind | the beam footprint straddles the edge: a mixed pixel |
| Doubled walls while driving (compensation off) | each sweep is re-projected with a single pose, as with a driver without IMU |

<p align="center"><img src="docs/media/ingame.jpg" alt="Unedited in-game captures (HUD in French)" width="100%"></p>
<p align="center"><sub>Unedited captures from the in-game benchmark, taken before the UI was translated (HUD in French; English since v1.1). The point cloud is drawn by the mod's own Direct3D 11 renderer.</sub></p>

## Validated, not tuned by eye

Ranges are not hand-tuned: each profile has one calibration point taken from its datasheet (a 10 % Lambertian target detected with
probability 0.90 at range R10), and everything else follows from the model. The benches then check that the model reproduces
**independent** datasheet figures it was never fitted to, and basic physics it must obey.

<p align="center"><img src="docs/media/detection.svg" alt="Probability of detection versus range, VLP-16 profile" width="860"></p>

| Check | Expected | Model |
|---|---|---|
| Livox Mid-40, 20 % / 80 % target (calibrated on 10 % only) | 130 m / 260 m | 127.3 m / 254.5 m |
| Livox rosette coverage at 0.1 / 0.5 / 1 s | 20 / 68 / 93 % | 18 / 68 / 94 % |
| 4× darker target → half the range (1/R²) | Pd 0.90 at 27.5 m | 0.897 |
| Lambert, 60° incidence | intensity ÷ 2 | 0.501 |
| VLP-16 range noise (1σ) | 1.5 cm | 1.50 cm |
| Rain 25 mm/h extinction | ~2.8 /km | 2.78 /km |
| Noon sun elevation at Los Santos' latitude, June / December | 79.4° / 32.5° | 79.4° / 32.5° |

All 53 physics checks and the equations are in **[docs/PHYSICS.md](docs/PHYSICS.md)**.

## Real data, end to end

<p align="center"><img src="docs/media/route.png" alt="Map of a 26.9 km recording session" width="100%"></p>

<table>
<tr>
<td width="50%"><img src="docs/media/bev.jpg" alt="Bird's-eye view of the exported map"></td>
<td width="50%"><img src="docs/media/station.jpg" alt="Terrestrial scanner station"><br><br>
<b>One reference session</b><br>
VLP-16 profile, 77 min 20 s, 26.9 km<br>
46,389 sweeps as PCD + 46,389 TUM poses<br>
14,147,740 points in the fused map (377.8 MiB)<br><br>
Every file passes <code>tools/verify_capture.py</code>: PCD headers and payload sizes, unit quaternions, monotonic time.<br><br>
<b><a href="https://martzloffeyden-hub.github.io/GTA-LIDAR/">Explore two real exports in the browser →</a></b><br>
<sub>colour by reflectivity, height, range, channel, echo cause or Doppler; click any point to inspect it.</sub>
</td>
</tr>
</table>

## How it works

```mermaid
flowchart LR
  P["Real scan pattern<br/>+ pose per shot"] --> R["Batched RAGE<br/>shape tests (C++)"]
  R --> T["Glass / foliage<br/>pass-through, water"]
  T --> M["LidarRules physics<br/>(C#, 2.3 µs/shot)"]
  M --> G["D3D11 splats in the<br/>present callback"]
  M --> W["Writer thread<br/>PCD · PLY · TUM"]
```

The game engine, not the physics, is the bottleneck. The in-game benchmark measured it before any design choice was made:

| Engine fact (measured) | Design answer |
|---|---|
| Scripts get about **10 asynchronous shape tests per frame** | synchronous probes, batched in native code, under a 4 ms/frame budget |
| A synchronous probe costs **20-40 µs** in the city, **60-130 µs** in forests | fire a stratified subset of the *real* grid; persistence completes coverage |
| The foliage collision flag doubles probe cost | off by default; map collision still sees trees |
| SHVDN loads every `.dll` under `scripts\` | native core shipped as `.native`, content-hashed copy, hot reload safe |
| The RAGE renderer must not notice us | our whole D3D11 pipeline lives in an `ID3DDeviceContextState`, swapped in and out per frame |

Details: **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

## Configuration

Keys: **Ctrl+Alt+I** sensor on/off · **Ctrl+Alt+O** menu · **Ctrl+Alt+U** PLY snapshot. Everything else lives in
`scripts\LidarV.ini` (sensor, return mode, colours, persistence, ray budget, probe flags, recording folder), commented in English.
From a clone, `scripts\install.ps1 -GameDir <GTA V>` and `scripts\uninstall.ps1` install a local build (recordings are moved aside,
never deleted).

> [!WARNING]
> Single-player only. Never load script mods in GTA Online.

### Build from source

```powershell
winget install BrechtSanders.WinLibs.POSIX.UCRT   # g++ for the native core
.\scripts\build.ps1 -GameDir "C:\Path\To\Grand Theft Auto V"
```

The build compiles both halves with warnings treated as failures, runs the 53 physics checks and the 10 GPU checks, verifies the
script type by reflection, and writes `build\BUILD_REPORT.txt` with SHA-256 hashes. The game folder is only used for compile-time
references.

### Reproduce every figure in this README

```powershell
csc /nologo /optimize+ /out:FigureData.exe src\LidarRules.cs tools\figures\FigureData.cs
.\FigureData.exe .
python tools\figures\render_figures.py --session "<GTA V>\scripts\LidarV\Captures\<session>" --csv .
```

`FigureData` runs the shipped model outside the game (scan patterns, detection curves); the renderer projects real exports with
eye-dome lighting. Nothing is drawn by hand.

## Repository layout

```
src/            C# mod: sensor model (LidarRules), engine, script/menu, writers, in-game benchmark
native/         C++17 core: batched natives + Direct3D 11 renderer
tests/          physics bench (53 checks) and GPU bench (10 checks)
tools/          capture verifier, figure pipeline (FigureData.cs + render_figures.py)
scripts/        build / install / uninstall (PowerShell)
docs/           GitHub Pages viewer (three.js), sample clouds, physics/architecture/format notes, figures
LidarV.ini      default configuration
```

## Limitations

Being explicit about what this is not:

* **Throughput.** The engine allows a few thousand shots per second, not 300,000. The mod fires the real grid and lets persistence
  fill it in; a single sweep is sparser than the hardware's.
* **Geometry is GTA's collision mesh**, which is simpler than the visual mesh (thin poles, foliage detail, interiors).
* **Material reflectances are representative values** mapped from GTA material hashes, not measurements of the game's assets.
* The in-game menu, HUD and notifications are in English; inline code comments, INI key names and bench output are still in French.

## Roadmap

* English bench output and code comments
* GTA V Enhanced: validate the [experimental DirectX 12 build](docs/ENHANCED_TESTING.md) in game, then merge it into the stable release
* Packed session container (one indexed file instead of 46k PCDs) and ROS 2 bag export
* Ground-truth semantic labels per point from GTA entity types
* A KISS-ICP / LIO benchmark on the recorded sessions (motion-compensated vs raw)

## Credits

Designed, directed and tested in game by **[martzloffeyden-hub](https://github.com/martzloffeyden-hub)**.
Code, sensor model, test benches, figures and documentation written with **[Claude](https://www.anthropic.com/claude)**
(Anthropic) in Claude Code, as an AI pair-programmer.

## Legal

LiDAR V is an independent, non-commercial fan project. It is not affiliated with or endorsed by Rockstar Games or Take-Two
Interactive. *Grand Theft Auto* and *GTA V* are trademarks of Take-Two Interactive. Velodyne, Ouster and Livox are trademarks of
their respective owners; sensor names refer to publicly documented specifications that the profiles imitate, and no vendor code
or firmware is used. This repository contains no game files; images and point clouds are captures of the game made with this mod.

Code is released under the [MIT License](LICENSE).

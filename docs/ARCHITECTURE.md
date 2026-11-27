# Architecture

LiDAR V is a hybrid **C# + C++** mod. The C# side (ScriptHookVDotNet 3) owns the sensor logic; a small native core owns the two
things managed code cannot do fast or safely inside a game process: batched engine calls and Direct3D 11 rendering.

```mermaid
flowchart LR
  subgraph GT["Game thread (one frame)"]
    A["Scan pattern<br/>real firing table,<br/>pose interpolated per shot"] --> B["Ray batch<br/>(budget: 4 ms)"]
    B --> C["LidarCore.CastSync<br/>batched RAGE shape tests<br/>via the SHV native invoker"]
    C --> D["Pass-through<br/>glass, foliage, fences<br/>+ water surface"]
    D --> E["LidarRules<br/>link budget, weather,<br/>echoes, noise, intensity"]
  end
  E --> F["GPU ring buffer<br/>524,288 points x 24 B"]
  E --> G["Recorder thread<br/>PCD / PLY / TUM"]
  F --> H["SHV present callback<br/>D3D11 point splats<br/>isolated device state"]
  E --> I["HUD + range image<br/>System.Drawing -> texture"]
  I --> H
```

## Frame loop

Every game frame, `LidarEngine` (C#):

1. reads the time elapsed since the last frame and asks the **scan pattern** for every firing in that interval
   (exact channel/azimuth/time), stratified down to the ray budget when the real rate cannot be met;
2. interpolates the sensor pose **at the time of each shot** (so motion distortion is physically correct, and optional);
3. sends the whole ray batch to the native core, which issues the RAGE shape tests through ScriptHookV's native invoker
   (`nativeInit / nativePush64 / nativeCall`) in one call. This must run in the game thread's TLS context, so the C# side wraps it in
   `SHVDN.ScriptDomain.ExecuteTaskWithGameThreadTlsContext`;
4. continues rays through transmissive hits (one pass-through, see budget below) and samples the water plane;
5. hands the ordered list of surfaces to `LidarRules.Physics.Shot`, which returns 0..n echoes;
6. pushes points to the GPU ring, the range image, the HUD and, when recording, to the writer thread.

The ray count adapts every frame to stay under `BudgetMs` (default 4 ms) and above `IpsMin` (20 FPS).

## Engine constraints measured in game

These numbers were measured by the in-game benchmark (`AutoTest.cs`, `[TestAuto] Actif = true`) and drove the design:

| Constraint | Measured | Consequence |
|---|---|---|
| Asynchronous shape tests available to scripts | about 10 launches per frame (~190 shots/s) | unusable for a LiDAR: the mod uses **synchronous** probes, bounded by a time budget instead |
| Cost of one synchronous probe | 20-40 µs in the city, 60-130 µs in forests | 4 ms/frame ≈ a few thousand shots/s; a real VLP-16 fires 289,352/s |
| Foliage collision flag (`256`) | ~2× probe cost | off by default (`FlagsSondes = 219`); map collision still sees trees and hedges |
| Sensor model per shot (C#) | 2.3 µs | physics is never the bottleneck |
| GPU point rendering | < 0.5 ms | rendering is never the bottleneck |
| Native GTA text for long HUD lines | not displayed | HUD drawn with System.Drawing and uploaded as a texture |

Because the engine caps the shot rate, LiDAR V fires on the **real sensor grid** (same channels, same azimuths) and lets coverage
converge through persistence (2 s by default) or mapping mode. A tripod scan (terrestrial scanner) raises the budget to 20 ms,
because the player is waiting anyway.

## Native core (`native/LidarCore.cpp`)

* **Batched natives**: `START_SHAPE_TEST_LOS_PROBE` / `GET_SHAPE_TEST_RESULT_INCLUDING_MATERIAL` and the synchronous variant,
  `GET_WATER_HEIGHT_NO_WAVES`, called directly through the invoker with the right argument packing (`ScrVec` is 8-byte aligned).
* **Rendering** in ScriptHookV's `presentCallbackRegister`. All our state lives in an `ID3DDeviceContextState`; the callback
  swaps it in with `SwapDeviceContextState` and swaps the game's back out, so the RAGE renderer never sees a changed binding.
  The GPU bench checks this pixel-exactly.
* Points are `{float x, y, z, t; uint a, b}` (24 bytes: position, timestamp, packed colour inputs) in a ring buffer; the vertex
  shader expands them to round, constant-pixel-size splats and drops points older than the persistence.
* `d3dcompiler_47` is loaded dynamically; the DLL is built with `-static`, so it needs nothing beyond Windows.

## Hot reload without locking files

SHVDN loads every `*.dll` it finds under `scripts\`, recursively. The native core is therefore shipped as
`scripts\LidarV\LidarCore.native`, copied to `scripts\LidarV\cache\LidarCore_<sha256>.native` and loaded with `LoadLibrary`.
A SHVDN `Reload()` can then swap in a new build while the game runs; the old module frees its GPU resources on `Aborted`.

## Threads

| Thread | Work |
|---|---|
| Game thread (SHVDN script) | pattern, probes, physics, GPU upload queue |
| Render thread (present callback) | D3D11 draw of points, range image, HUD |
| Recorder thread | every disk write (PCD per sweep, PLY map, TUM trajectory): the frame never waits on the disk |

## Source map

| File | Lines | Role |
|---|---|---|
| `src/LidarRules.cs` | ~1,000 | sensor profiles, scan patterns, NIR material table, weather, link budget, echoes, noise |
| `src/LidarEngine.cs` | ~700 | per-frame engine: timing, poses, probes, pass-through, water, spray volumes, recorder |
| `src/LidarScript.cs` | ~500 | SHVDN entry point, LemonUI menu, keys, sensor mounting, view modes |
| `src/AutoTest.cs` | ~200 | 18-step in-game benchmark with GPU screenshots |
| `src/CloudWriter.cs` | ~150 | PCD v0.7, binary PLY, TUM writers |
| `src/CoreInterop.cs` | ~80 | byte-exact structs and function pointers into the native core |
| `src/HudTexture.cs` | ~70 | HUD panel rendered to a texture |
| `native/LidarCore.cpp` | ~800 | batched natives, D3D11 renderer, isolated state, BMP capture |
| `tests/LidarTests.cs` | ~300 | 53-check physics bench |
| `tests/RenderTest.cs` | ~100 | 10-check GPU bench on a real D3D11 device |

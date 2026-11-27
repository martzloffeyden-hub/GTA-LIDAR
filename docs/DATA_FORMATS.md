# Output data

Everything is written under `scripts\LidarV\Captures` in formats that real LiDAR drivers produce, so the data drops straight into
PCL / ROS tooling, CloudCompare, Open3D, KISS-ICP or the [web viewer](https://martzloffeyden-hub.github.io/GTA-LIDAR/).

## Recording session `Captures/<yyyyMMdd_HHmmss>_<SENSOR>/`

| File | Content |
|---|---|
| `balayages/*.pcd` | one binary PCD v0.7 per sweep, **sensor frame at the time of each shot** (x right, y forward, z up, metres) |
| `trajectoire_tum.txt` | TUM trajectory `t x y z qx qy qz qw`, end-of-sweep pose, GTA world frame (x east, y north, z up) |
| `carte_monde.ply` | accumulated map in world frame, re-centred on the origin written in the header comment |
| `capteur.txt` | sensor model, return mode, motion-compensation flag, frame conventions |

Single-frame snapshots (`Ctrl+Alt+U`) are written as `capture_*.ply` (world frame, re-centred).

### PCD fields (per sweep)

| Field | Type | Meaning |
|---|---|---|
| `x y z` | F32 | metres, sensor frame |
| `intensity` | F32 | 0-100 calibrated diffuse reflectivity (%), 101-255 retro-reflector |
| `ring` | U16 | channel rank sorted by elevation, 0 = lowest (ROS convention) |
| `time` | F32 | seconds since the start of the sweep |
| `return` | U8 | echo index (Dual mode: strongest / last) |
| `kind` | U8 | echo cause, see below |

### PLY fields (map and snapshots), 28 bytes per point

`x y z` (F32) · `intensity ring kind cls` (U8) · `range velocity time` (F32). `cls` is the optical material class,
`velocity` the FMCW radial velocity (m/s, 0 for time-of-flight sensors).

### `kind` - why a point exists

| 0 surface | 1 glass | 2 foliage | 3 water | 4 rain | 5 fog | 6 snow | 7 spray |
|---|---|---|---|---|---|---|---|
| **8 dust** | **9 sun** | **10 retro halo** | **11 mixed pixel** | **12 ego vehicle** | **13 false alarm** | **14 smoke** | **15 retro-reflector** |

This ground-truth label is what makes the data useful for research: a de-noising or weather-filtering algorithm can be scored
against the exact cause of every artefact (the viewer's *Remove artefacts* button does exactly that).

### `cls` - optical material classes

`0` generic · `1` asphalt · `2` lane paint · `3` concrete · `4` stone · `5` brick · `6` dry sand · `7` wet sand · `8` soil · `9` mud ·
`10` gravel · `11` snow · `12` ice · `13` grass · `14` foliage · `15` bark · `16` metal · `17` chain-link · `18` wood · `19` dark roof ·
`20` tile · `21` plastic · `22` rubber · `23` fabric · `24` plaster · `25` paper · `26` glass · `27` opaque glass · `28` car paint ·
`29` car plastic · `30` car glass · `31` water · `32` oil · `33` body · `34` screen · `35` lights · `36` soft top · `37` hay · `38` sign

## Checking a recording

```powershell
python tools\verify_capture.py "<GTA V>\scripts\LidarV\Captures\20261125_190748_VLP16"
```

Validates every PCD header and payload size, ring/time ranges, unit quaternions and monotonic timestamps of the TUM file, and the
PLY payload size.

## Reference session used in this repository

| | |
|---|---|
| Sensor | Velodyne VLP-16 profile, strongest return, motion-compensated |
| Duration | 77 min 20 s (timestamps 759.5 → 5,400.4 s) |
| Distance | 26.9 km (sum of TUM pose increments) |
| Sweeps | 46,389 PCD files, 46,389 TUM poses |
| Map | 14,147,740 points, 377.8 MiB |

The full session (≈ 11 GB on disk because of 46k small files) is not in the repository; `docs/data/` holds two smaller real exports
used by the viewer.

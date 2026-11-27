# Sensor physics

The sensor model lives in a single game-independent file, [`src/LidarRules.cs`](../src/LidarRules.cs). The game only supplies
ray hits (distance, surface normal, material hash, entity); everything that turns a hit into a LiDAR return is computed here,
and is unit-tested outside the game by [`tests/LidarTests.cs`](../tests/LidarTests.cs) (53 checks, listed at the end).

## 1. Link budget

For every shot, each surface crossed by the ray yields a received signal

$$
S(R) \;=\; K_c \,\cdot\, \rho_\text{eff} \,\cdot\, \underbrace{e^{-2\alpha R}}_{T^2(R)} \,\cdot\, \underbrace{\left(1-e^{-(R/0.6R_\text{min})^2}\right)}_{\text{overlap } O(R)} \;/\; R^2
$$

* $K_c$ is **not a free parameter**: each profile is calibrated so that a 10 % Lambertian target at the datasheet range
  $R_{10}$ is detected with probability 0.90 under the datasheet's ambient light:
  $K_c = 1.4655 \cdot \theta_\text{ref} \cdot R_{10}^2 / 0.1$.
* $\rho_\text{eff} = \rho_\lambda \cos\theta_i + \text{specular lobe}(\theta_i) + \text{retro-reflection}$, with
  $\rho_\lambda$ taken at the sensor wavelength (865 / 903 / 905 / 1550 nm) from a 39-class NIR material table.
* The $1/R^2$ law follows from an extended target (the beam footprint is smaller than the surface).

## 2. Detection threshold and probability

Solar background raises the shot-noise floor. The relative threshold is

$$\theta = 1 + 0.25\,k_\text{sun}\sqrt{E_\text{bg}\,\rho_\text{bg}}\qquad(\theta = 1 \text{ at night})$$

and the probability of detection is a Gaussian approximation of the matched-filter statistics:

$$P_d = \Phi\!\left(\frac{S-\theta}{0.3\sqrt{S\,\theta}}\right)$$

The sun direction is computed for Los Santos' latitude (34.05° N) from the in-game date and clock, so a sensor looking into the
sun is blinded (false points) and range shrinks at noon. FMCW (coherent detection) has $k_\text{sun}=0$.

<p align="center"><img src="media/detection.svg" alt="Detection probability vs range for the VLP-16 profile" width="860"></p>

## 3. Atmosphere and precipitation

Extinction combines the **Kim** aerosol model (spectral dependence on visibility $V$) with empirical rain and snow terms:

$$\alpha\;[\text{km}^{-1}] = \frac{3.912}{V}\left(\frac{\lambda}{550\,\text{nm}}\right)^{-q(V)} + 0.365\,R_\text{rain}^{0.63} + 1.8\,R_\text{snow}^{0.7}$$

* **Fog backscatter** produces the characteristic "wall" of false returns close to the sensor:
  $S_\text{fog}(r) = K_c\,\eta\,\alpha_\text{aer}\,O_f(r)^2\,e^{-2\alpha r}/r^2$, whose peak is evaluated each time the weather changes.
* **Rain drops and snowflakes** are drawn as discrete near-range returns (2-6 % of shots in heavy rain), none under a roof.
* **Wet roads** darken and turn specular: at grazing incidence the beam is mirrored away, leaving holes in front of the car.
* **Wheel spray and dust** are ellipsoidal volumes attached to moving vehicles, intersected analytically.
* **Snow** is bright at 905 nm ($\rho \approx 0.85$) and dark at 1550 nm ($\rho \approx 0.12$, ice absorption).

## 4. Multi-echo, glass, foliage

Rays continue through partially transmitting media (glass $T \approx 0.65$-$0.85$, foliage porosity 0.55, chain-link 0.80).
Each surface along the ray produces a candidate echo; echoes closer than the pulse width are **merged** (energy-weighted range,
a mixed pixel), then the configured **return mode** selects Strongest / Last / First / Dual, exactly like the hardware.
Beam footprints straddling an edge produce the well-known **ghost points** between foreground and background.

## 5. Measurement noise and calibration

* Range noise $\sigma_R = \sigma_0 + \sigma_k R$ (VLP-16: 1.5 cm), 2 mm quantisation, range walk at low SNR.
* Per-channel gain and bias drawn from the sensor **serial number** seed: two "units" of the same model differ like real ones.
* Calibrated 8-bit intensity: 0-100 = diffuse reflectivity in %, 101-255 = retro-reflectors (Velodyne convention),
  saturation and **blooming** halos around retro-reflective signs and plates.
* **Motion distortion**: without compensation each sweep is re-projected with the end-of-sweep pose, like a driver without IMU.
* **FMCW**: radial velocity per point from the relative velocity of the hit entity, with $\sigma_v = 3$ cm/s.

## 6. Scan patterns

Firing tables follow the manufacturers' timing: VLP-16 interleaved firing order with a 55.296 µs cycle (289,352 shots/s),
HDL-64E two blocks with per-laser azimuth corrections (KITTI style), OS1-128 staggered columns, Livox Mid-40 non-repetitive
Risley-prism rosette, FMCW raster, terrestrial-scanner dome. When the per-frame ray budget is below the real rate, shots are
**stratified sub-samples of the real grid** (same channels, same azimuths), so coverage converges with persistence.

<p align="center"><img src="media/scan_patterns.png" alt="Scan pattern atlas" width="100%"></p>

## 7. Validation bench (53 checks, `tests/LidarTests.cs`)

All values below are printed by the bench on every build (`scripts/build.ps1`); the bench fails the build on any regression.

| Group | Check | Result |
|---|---|---|
| Link budget vs datasheets | VLP-16 / HDL-32E / HDL-64E / OS1-128 / Mid-40 / FMCW / TLS: 10 % target at R10 (55 / 45 / 50 / 90 / 90 / 200 / 70 m) → 90 % detection | Pd = 0.900 (×7) |
| | Livox Mid-40: 20 % target → 130 m (datasheet) | 127.3 m |
| | Livox Mid-40: 80 % target → 260 m (datasheet) | 254.5 m |
| | HDL-64E: cars/foliage 80 % → 120 m (datasheet bound) | 120.0 m |
| Monte-Carlo, full chain | VLP-16, 10 % at 55 m | 0.898 |
| | VLP-16, 10 % at 80 m nearly invisible | 0.109 |
| | VLP-16, 10 % at 30 m always seen | 1.000 |
| | 1/R² law: 4× darker target → half the range (2.5 % at 27.5 m) | 0.897 |
| Incidence, intensity, noise | Calibrated intensity: 50 % target → ~50 | 50.0 |
| | Lambert: 60° incidence → intensity / 2 | 0.501 |
| | VLP-16 range noise ~1.5 cm (1σ) | 1.50 cm |
| | Mean bias < 1 cm at high signal | -0.02 cm |
| | 2 mm range quantisation | ✓ |
| | 10 % target → intensity ~10 | 10.0 |
| | Retro-reflective sign → intensity > 100 | 255 |
| | Retro-reflector at 1.5 m saturates | 255 |
| | Blooming halo around retro-reflectors | 1131 halo pts / 200 shots |
| Materials and weather | Wet road at 25 m, grazing incidence: holes in the cloud | dry 0.75 / wet 0.10 |
| | Black car at 40 m, 60°: almost invisible (white: seen) | black 0.11 / white 1.00 |
| | Black car head-on: clear-coat specular return | 1.00 |
| | Window at 30°: beam goes through (wall behind) | 4000/4000 |
| | Dual return: glass reflection (strongest) + wall (last) | 1000/1000 |
| | Rain 25 mm/h extinction ~2.8 /km | 2.78 /km |
| | Fog (looking at the sky): near-sensor wall, dense only in thick fog | V=30 m 1.00 / 200 m 0.14 / 1 km 0.000 |
| | Fog V = 50 m: range on 10 % target collapses | 15.9 m |
| | Heavy rain: drops detected near the sensor (2-6 % of shots) | 3.8 % |
| | Under a roof: no drops | ✓ |
| | Snow: bright at 905 nm, dark at 1550 nm | 85 vs 12 |
| Mixed pixels, sun, Doppler | Edges: ghost points between foreground and background | 7.8 % of points |
| | Looking at the sun: detector dazzled (false points) | 1588/2000 |
| | FMCW (coherent): insensitive to the sun | ✓ |
| | OS1: longer range at night than in full sun (10 % at 120 m) | day 0.28 / night 0.84 |
| | FMCW: radial velocity of a car at 10 m/s | 10.000 m/s |
| Scan patterns | VLP-16: 289,350 shots/s (16 lasers, 55.296 µs cycle) | 28,944 shots / 100 ms |
| | Azimuth resolution 0.2° at 10 Hz | 0.1991° |
| | Rings sorted by elevation (ROS `ring` field) | ✓ |
| | Stratified sub-sampling: uniform coverage (azimuth and rings) | sectors 275-281, min ring 621 |
| | Livox rosette coverage 20 / 68 / 93 % at 0.1 / 0.5 / 1 s (datasheet) | 18 / 68 / 94 % |
| | Terrestrial scanner: full dome 360° × (-55..+90°) | 13,140 shots, 180 × 73 |
| Geometry, sun, utilities | Noon sun in Los Santos: 79° in June, 32° in December | 79.4 / 32.5 |
| | The sun rises in the east | (0.966, -0.158, 0.206) |
| | Motion distortion without compensation = displacement during the sweep | 2.000 m |
| | Ray / ellipsoid (spray volume) intersection | 4 .. 6 |
| | Half-float conversion (GPU upload) | ✓ |
| | `joaat` hash (GTA model names) | B779A091 |
| | GTA material → optical class mapping | ✓ |
| Performance | Model cost per shot negligible vs a GTA probe (20-130 µs measured in game) | 2.30 µs |

The GPU bench ([`tests/RenderTest.cs`](../tests/RenderTest.cs), 10 checks) creates a real Direct3D 11 device, renders through the
exact in-game code path and reads pixels back: exact projection (x = 2 m at 10 m lands on pixel 382), persistence expiry,
constant pixel size, sensor-view veil, BMP capture fidelity, and **the host's D3D state left untouched** (`SwapDeviceContextState`).

## Sources for parameters

Datasheet values (ranges, channel layouts, timings, rosette coverage) come from the public datasheets and user manuals of the
Velodyne VLP-16 / HDL-32E / HDL-64E S2, Ouster OS1 Rev 7 and Livox Mid-40. Atmospheric terms follow Kim et al. (2001) for
aerosols and the empirical rain/snow extinction laws reported for 905/1550 nm LiDAR (e.g. Wojtanowski et al., 2014).
NIR reflectances are typical values from remote-sensing spectral libraries and automotive LiDAR test reports; they are
*representative*, not measured on GTA assets, and are the main source of model uncertainty.

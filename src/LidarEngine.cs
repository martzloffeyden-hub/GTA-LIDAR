// LiDAR V : moteur dans le jeu. Chaque image : lecture des sondes lancees a l'image precedente, lancement des tirs de
// l'intervalle de temps ecoule (motif reel du capteur, pose interpolee au temps de chaque tir), continuation a travers
// vitres/feuillage/grillages, detection de la surface de l'eau, nuages de projections et de poussiere derriere les roues,
// puis modele physique (LidarRules) et sorties (GPU, image de distance, enregistrement).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using GTA;
using GTA.Chrono;
using GTA.Math;
using GTA.Native;

namespace LidarV
{
    internal sealed class Job
    {
        public double T; public int Channel, Ring; public float Az, El;
        public Pose FirePose;
        public V3 Origin, Dir, RayStart;
        public float Start, MaxRange;
        public int Depth, NHits;
        public readonly Surface[] Hits = new Surface[4];
    }

    internal sealed class EntInfo
    {
        public int Type;            // 1 pieton, 2 vehicule, 3 objet
        public float Rho = -1f, SpecMul = 1f;
        public bool Emergency, RetroProp;
        public float MinY, MaxY, MinZ;
        public V3 Vel; public int VelFrame = -1;
        public int Stamp;
    }

    internal struct WeatherInfo { public float Vis, Clear; public bool SnowGround; public WeatherInfo(float v, float c, bool s) { Vis = v; Clear = c; SnowGround = s; } }

    public sealed partial class LidarScript
    {
        private sealed class NativeTask : SHVDN.IScriptTask
        {
            public LidarScript S;
            public void Run() { S.NativeBatch(); }
        }

        // ---------------------------------------------------------------- etat du moteur
        private Core core;
        private Physics phys;
        private ScanPattern pattern;
        private SensorProfile profile;
        private readonly Rng rng = new Rng((ulong)DateTime.Now.Ticks);
        private readonly Stats stats = new Stats();
        private RingEdge[] edges;
        private double simT, scanT;
        private Pose pose, prevPose; private bool havePose;
        private V3 sensorVel;
        private int ignoreEntity, egoVehicle, egoPed;
        private Vehicle mountVeh; private Prop puck; private float mountTop, mountFront;
        private readonly NativeTask task = new NativeTask();

        private readonly List<Job> freeJobs = new List<Job>();
        private readonly List<Job> toCast = new List<Job>(), continuations = new List<Job>();
        private readonly List<Firing> firings = new List<Firing>();
        private NRay[] rayBuf = new NRay[16384];
        private NHit[] hitBuf = new NHit[16384];
        private int nCast;
        private int budget = 400;
        private float tickMs, taskMs;

        private readonly Surface[] noHits = new Surface[0];
        private readonly LidarPoint[] ptBuf = new LidarPoint[16];
        private readonly List<NPoint> gpuBatch = new List<NPoint>(8192);
        private NPoint[] mirror; private long mirrorTotal;

        // eau : hauteur par cellule de 24 m (NaN = pas d'eau), resolue par lots dans la tache native
        private readonly Dictionary<long, float> water = new Dictionary<long, float>();
        private readonly HashSet<long> waterPending = new HashSet<long>();
        private readonly List<long> waterReq = new List<long>();
        private float[] waterXY = new float[64], waterOut = new float[32];
        private int nWater;

        // meteo
        private static readonly Dictionary<uint, WeatherInfo> weatherTable = BuildWeather();
        private Weather weather = Physics.Clear();
        private float weatherT, volumeT, wetness, rainNow, snowNow;
        private bool snowGround, coverProbe; private int coveredHits;
        private NRay coverRay;
        private string weatherName = "?";
        private readonly Volume[] vols = new Volume[16]; private int nVols;

        // materiaux et entites
        private readonly Dictionary<uint, byte> matClass = new Dictionary<uint, byte>();
        private readonly Dictionary<uint, string> matName = new Dictionary<uint, string>();
        private readonly Dictionary<uint, int> matSeen = new Dictionary<uint, int>();
        private readonly Dictionary<uint, int> unknownMat = new Dictionary<uint, int>();
        private readonly Dictionary<int, EntInfo> ents = new Dictionary<int, EntInfo>();
        private readonly HashSet<uint> retroModels = new HashSet<uint>();
        private int frameNo;

        // balayages (sortie brute non compensee + enregistrement)
        private long sweepIdx = -1;
        private double sweepStartT;
        private readonly List<LidarPoint> rawHold = new List<LidarPoint>();
        private readonly List<Pose> rawPose = new List<Pose>();
        private readonly List<SensorSample> sweepSamples = new List<SensorSample>();
        private Recorder rec;

        // ---------------------------------------------------------------- initialisation
        private bool InitEngine()
        {
            if (core != null) return true;
            string src = Path.GetFullPath(@"scripts\LidarV\LidarCore.native");
            if (!File.Exists(src)) { Log("LidarCore.native missing: " + src); return false; }
            byte[] bytes = File.ReadAllBytes(src);
            string hash;
            using (System.Security.Cryptography.SHA1 sha = System.Security.Cryptography.SHA1.Create()) hash = BitConverter.ToString(sha.ComputeHash(bytes), 0, 4).Replace("-", "");
            string dir = Path.GetFullPath(@"scripts\LidarV\cache");
            Directory.CreateDirectory(dir);
            string copy = Path.Combine(dir, "LidarCore_" + hash + ".native");
            if (!File.Exists(copy)) File.WriteAllBytes(copy, bytes);
            foreach (string old in Directory.GetFiles(dir, "LidarCore_*.native")) if (!string.Equals(old, copy, StringComparison.OrdinalIgnoreCase)) { try { File.Delete(old); } catch { } }
            core = new Core(copy);
            int st = core.Init(Path.GetFullPath(@"scripts\LidarV\LidarCore.log"), capacity, viewLatency);
            core.SetNatives((ulong)Hash.START_SHAPE_TEST_LOS_PROBE, (ulong)Hash.START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE,
                (ulong)Hash.GET_SHAPE_TEST_RESULT_INCLUDING_MATERIAL, (ulong)Hash.GET_WATER_HEIGHT_NO_WAVES);
            Log("LidarCore " + hash + " v" + core.Version() + " init=" + st + (st < 2 ? " (" + core.LastError() + ")" : ""));
            if (st == 0) { core = null; return false; }
            gpuOk = st >= 2;
            foreach (MaterialHash m in Enum.GetValues(typeof(MaterialHash)))
            {
                uint h = unchecked((uint)m);
                string n = Enum.GetName(typeof(MaterialHash), m);
                matClass[h] = Optics.FromMaterialName(n);
                matName[h] = n;
            }
            LoadRetroModels();
            mirror = new NPoint[capacity];
            task.S = this;
            return true;
        }

        private void LoadRetroModels()
        {
            string[] builtin = { "prop_roadcone01a", "prop_roadcone01b", "prop_roadcone01c", "prop_roadcone02a", "prop_roadcone02b", "prop_roadcone02c",
                "prop_mp_cone_01", "prop_mp_cone_02", "prop_mp_cone_03", "prop_mp_cone_04", "prop_barrier_work01a", "prop_barrier_work05", "prop_barrier_work06a",
                "prop_trafficdiv_01", "prop_trafficdiv_02", "prop_consign_01a", "prop_consign_02a", "prop_sign_road_01a", "prop_sign_road_02a", "prop_sign_road_03a" };
            foreach (string b in builtin) retroModels.Add(Physics.Joaat(b));
            try
            {
                string list = @"scripts\ObjectList.ini";
                if (File.Exists(list))
                    foreach (string line in File.ReadAllLines(list))
                    {
                        string n = line.Trim().ToLowerInvariant();
                        int eq = n.IndexOf('='); if (eq >= 0) n = n.Substring(0, eq).Trim();
                        if (n.Length == 0 || n.StartsWith(";") || n.StartsWith("[")) continue;
                        if (n.Contains("sign_road") || n.Contains("roadsign") || n.Contains("traffic_sign") || n.Contains("cone") || n.Contains("barrier_work")
                            || n.Contains("bollard") || n.Contains("trafficdiv") || n.Contains("consign") || n.Contains("reflect") || n.Contains("streetsign") || n.Contains("sign_freeway"))
                            retroModels.Add(Physics.Joaat(n));
                    }
            }
            catch (Exception e) { Log("ObjectList.ini unreadable: " + e.Message); }
            Log("Retro-reflective models: " + retroModels.Count);
        }

        private void SetupSensor(SensorProfile p)
        {
            profile = p;
            phys = new Physics(p, (ulong)serial);
            phys.WeatherEffects = weatherOn; phys.SunEffects = sunOn; phys.EdgeEffects = edgesOn; phys.Blooming = bloomOn;
            pattern = new ScanPattern(p);
            if (p.Pattern == PatternKind.Dome) pattern.SetDomeResolution(tlsRes);
            edges = new RingEdge[Math.Max(1, p.Pattern == PatternKind.Raster ? p.RasterRows : p.Channels)];
            for (int i = 0; i < edges.Length; i++) edges[i] = new RingEdge();
            scanT = simT; sweepIdx = -1; rawHold.Clear(); rawPose.Clear(); sweepSamples.Clear();
            phys.SetWeather(weather);
            SetupPanel();
            if (puck != null) { DeletePuck(); mountVeh = null; }
            Log("Sensor: " + p.Name + " (" + p.Note + ")");
        }

        // ---------------------------------------------------------------- monture du capteur
        private static V3 V(Vector3 v) { return new V3(v.X, v.Y, v.Z); }
        private static Vector3 G(V3 v) { return new Vector3(v.X, v.Y, v.Z); }

        private bool UpdateMount(float dt)
        {
            Ped me = Game.Player.Character;
            if (me == null || !me.Exists()) return false;
            egoPed = me.Handle;
            Pose p;
            if (tlsActive)
            {
                p = tlsPose; ignoreEntity = 0; egoVehicle = 0; sensorVel = new V3(0, 0, 0);
            }
            else if (me.IsInVehicle() && me.CurrentVehicle != null && me.CurrentVehicle.Exists())
            {
                Vehicle v = me.CurrentVehicle;
                if (mountVeh == null || mountVeh.Handle != v.Handle) AttachPuck(v);
                bool flat = profile.Pattern == PatternKind.Rosette || profile.Pattern == PatternKind.Raster;
                V3 o = V(v.GetOffsetPosition(new Vector3(0f, flat ? mountFront : 0f, mountTop + profile.PuckHeight + 0.03f + mountExtra)));
                p.O = o; p.R = V(v.RightVector); p.F = V(v.ForwardVector); p.U = V(v.UpVector);
                if (flat)
                {
                    // capteur frontal incline de 3 deg vers la route
                    float a = 3f * (float)Math.PI / 180f;
                    V3 f = (p.F * (float)Math.Cos(a) - p.U * (float)Math.Sin(a)).Normalized();
                    p.U = V3.Cross(p.R, f).Normalized(); p.F = f;
                }
                ignoreEntity = 0; egoVehicle = v.Handle;
                sensorVel = V(v.Velocity);
            }
            else
            {
                if (mountVeh != null) { DeletePuck(); mountVeh = null; }
                V3 o = V(me.Position) + new V3(0f, 0f, 1.05f + mountExtra);       // capteur dorsal (cartographie mobile)
                V3 f = profile.Pattern == PatternKind.Spinning ? V(me.ForwardVector) : V(GameplayCamera.Direction);
                if (profile.Pattern == PatternKind.Spinning) f = new V3(f.X, f.Y, 0f);
                f = f.Normalized();
                V3 r = V3.Cross(f, new V3(0, 0, 1)).Normalized();
                p.O = o; p.F = f; p.R = r; p.U = V3.Cross(r, f).Normalized();
                ignoreEntity = me.Handle; egoVehicle = 0;
                sensorVel = V(me.Velocity);
            }
            if (!havePose) { prevPose = p; havePose = true; } else prevPose = pose;
            pose = p;
            return true;
        }

        private void AttachPuck(Vehicle v)
        {
            DeletePuck();
            mountVeh = v;
            Vector3 mn, mx;
            v.Model.GetDimensions(out mn, out mx);
            mountTop = mx.Z; mountFront = mx.Y * 0.45f;
            if (!showPuck) return;
            foreach (string name in new[] { "prop_h4_caviar_tin_01a", "prop_ld_can_01", "prop_coke_tin_01" })
            {
                Model m = new Model(name);
                if (!m.IsInCdImage || !m.Request(1000)) continue;
#pragma warning disable 618   // obsolete in SHVDN nightly, but the only spawn API SHVDN Enhanced has
                Prop pr = World.CreateProp(m, v.Position + new Vector3(0f, 0f, 3f), false, false);   // World.CreateProp: also in SHVDN Enhanced
#pragma warning restore 618
                if (pr == null) continue;
                pr.IsCollisionEnabled = false;
                bool flat = profile.Pattern == PatternKind.Rosette || profile.Pattern == PatternKind.Raster;
                Function.Call(Hash.ATTACH_ENTITY_TO_ENTITY, pr.Handle, v.Handle, 0, 0f, flat ? mountFront : 0f, mountTop + profile.PuckHeight * 0.5f, 0f, 0f, 0f, false, false, false, false, 2, true);
                puck = pr;
                m.MarkAsNoLongerNeeded();
                break;
            }
        }

        private void DeletePuck()
        {
            if (puck != null) { try { if (puck.Exists()) puck.Delete(); } catch { } puck = null; }
        }

        // ---------------------------------------------------------------- meteo et soleil
        private static Dictionary<uint, WeatherInfo> BuildWeather()
        {
            Dictionary<uint, WeatherInfo> d = new Dictionary<uint, WeatherInfo>();
            Action<string, float, float, bool> add = (n, v, c, s) => d[Physics.Joaat(n)] = new WeatherInfo(v, c, s);
            add("EXTRASUNNY", 50f, 1.0f, false); add("CLEAR", 35f, 0.95f, false); add("NEUTRAL", 25f, 0.75f, false);
            add("SMOG", 5f, 0.7f, false); add("FOGGY", 0.12f, 0.25f, false); add("OVERCAST", 15f, 0.3f, false);
            add("CLOUDS", 25f, 0.6f, false); add("CLEARING", 12f, 0.5f, false); add("RAIN", 6f, 0.2f, false);
            add("THUNDER", 3f, 0.1f, false); add("SNOW", 2f, 0.3f, true); add("BLIZZARD", 0.35f, 0.15f, true);
            add("SNOWLIGHT", 5f, 0.45f, true); add("XMAS", 10f, 0.5f, true); add("HALLOWEEN", 0.4f, 0.2f, false);
            return d;
        }

        private static string WeatherNameOf(uint h)
        {
            foreach (string n in new[] { "EXTRASUNNY", "CLEAR", "NEUTRAL", "SMOG", "FOGGY", "OVERCAST", "CLOUDS", "CLEARING", "RAIN", "THUNDER", "SNOW", "BLIZZARD", "SNOWLIGHT", "XMAS", "HALLOWEEN" })
                if (Physics.Joaat(n) == h) return n;
            return h.ToString("X8");
        }

        private void UpdateWeather(float dt)
        {
            weatherT -= dt;
            if (weatherT > 0f) return;
            float step = 0.5f;
            weatherT = step;
            uint prev, next; float pct;
            using (OutputArgument a = new OutputArgument(), b = new OutputArgument(), c = new OutputArgument())
            {
                Function.Call(Hash.GET_CURR_WEATHER_STATE, a, b, c);
                prev = unchecked((uint)a.GetResult<int>()); next = unchecked((uint)b.GetResult<int>()); pct = c.GetResult<float>();
            }
            WeatherInfo wp, wn;
            if (!weatherTable.TryGetValue(prev, out wp)) wp = new WeatherInfo(25f, 0.7f, false);
            if (!weatherTable.TryGetValue(next, out wn)) wn = wp;
            pct = Math.Max(0f, Math.Min(1f, pct));
            weatherName = WeatherNameOf(pct < 0.5f ? prev : next);
            rainNow = Function.Call<float>(Hash.GET_RAIN_LEVEL);
            snowNow = Function.Call<float>(Hash.GET_SNOW_LEVEL);
            snowGround = pct < 0.5f ? wp.SnowGround : wn.SnowGround;
            if (rainNow > 0.02f) wetness = Math.Min(1f, wetness + rainNow * step / 30f);
            else wetness = Math.Max(0f, wetness - step / 600f);

            Weather w = new Weather();
            w.VisibilityKm = (float)Math.Exp(Math.Log(wp.Vis) * (1f - pct) + Math.Log(wn.Vis) * pct);
            w.RainMmH = rainNow * 25f;
            w.SnowMmH = snowNow * 2.5f;
            w.Wetness = wetness;
            bool interior = Function.Call<int>(Hash.GET_INTERIOR_FROM_ENTITY, Game.Player.Character.Handle) != 0;
            w.Covered = interior || coveredHits >= 2;
            float clear = wp.Clear * (1f - pct) + wn.Clear * pct;
            // natifs directs : GameClock ne suit pas SET_CLOCK_TIME quand l'horloge est en pause (constate en jeu)
            float hour = Function.Call<int>(Hash.GET_CLOCK_HOURS) + Function.Call<int>(Hash.GET_CLOCK_MINUTES) / 60f;
            w.SunDir = Physics.SunDirection(Function.Call<int>(Hash.GET_CLOCK_MONTH), Function.Call<int>(Hash.GET_CLOCK_DAY_OF_MONTH), hour, 34.05f);
            float sd, sk; Physics.Illuminance(w.SunDir, clear, out sd, out sk);
            w.SunKlx = sd; w.SkyKlx = sk;
            w.SnowGround = snowGround;
            weather = w;
            phys.SetWeather(w);
            coverProbe = true;   // sonde verticale : toit / tunnel au-dessus du capteur ?
        }

        // nuages de projections d'eau (chaussee mouillee) et de poussiere (hors route) derriere les vehicules rapides
        private void UpdateVolumes(float dt)
        {
            volumeT -= dt;
            if (volumeT > 0f) return;
            volumeT = 0.25f;
            nVols = 0;
            if (!weatherOn) return;
            Vehicle[] near = World.GetNearbyVehicles(G(pose.O), 70f);
            foreach (Vehicle v in near)
            {
                if (nVols >= vols.Length) break;
                if (v == null || !v.Exists()) continue;
                float sp = v.Speed;
                if (sp < 6f) continue;
                Vector3 mn, mx; v.Model.GetDimensions(out mn, out mx);
                bool offroad = !Function.Call<bool>(Hash.IS_POINT_ON_ROAD, v.Position.X, v.Position.Y, v.Position.Z, v.Handle);
                float kap; byte kind; float rho;
                if (wetness > 0.25f && !offroad && sp > 8f) { kap = 0.9f * wetness * Math.Min(1f, sp / 25f); kind = Kind.Spray; rho = 0.06f; }
                else if (offroad && wetness < 0.3f && !snowGround) { kap = 0.7f * Math.Min(1f, sp / 18f) * (1f - wetness); kind = Kind.Dust; rho = 0.18f; }
                else continue;
                float len = 1.5f + 0.12f * sp;
                V3 f = V(v.ForwardVector), r = V(v.RightVector), u = V(v.UpVector);
                Volume vol;
                vol.C = V(v.GetOffsetPosition(new Vector3(0f, mn.Y - len * 0.5f, mn.Z + 0.55f + 0.01f * sp)));
                vol.Ax = r * ((mx.X - mn.X) * 0.5f + 0.4f); vol.Ay = f * (len * 0.5f); vol.Az = u * (0.45f + 0.025f * sp);
                vol.Kappa = kap; vol.Rho = rho; vol.Kind = kind;
                vols[nVols++] = vol;
            }
        }

        // ---------------------------------------------------------------- tache native (contexte TLS du jeu)
        // Sondes SYNCHRONES : la reserve de sondes asynchrones des scripts GTA ne tient que quelques tests par image
        // (mesure en jeu : ~8 lancements/image, 190 tirs/s). En synchrone, aucun plafond : le cout est borne par le budget de temps.
        private int benchFlags, benchOptions, benchStarted;
        private int[] benchHandles = new int[1024];

        private unsafe void NativeBatch()
        {
            if (passMode == 2) { fixed (NRay* r = rayBuf) fixed (NHit* o = hitBuf) core.CastSync(r, nCast, benchFlags, ignoreEntity, benchOptions, o); return; }
            if (passMode == 3) { fixed (NRay* r = rayBuf) fixed (int* h = benchHandles) benchStarted = core.Cast(r, nCast, benchFlags, ignoreEntity, benchOptions, h); return; }
            if (passMode == 4) { fixed (int* h = benchHandles) fixed (NHit* o = hitBuf) core.Collect(h, nCast, o); return; }
            if (nCast > 0) fixed (NRay* r = rayBuf) fixed (NHit* o = hitBuf) core.CastSync(r, nCast, probeFlags, ignoreEntity, probeOptions, o);
            if (passMode != 0) return;
            if (nWater > 0)
            {
                Stopwatch ws = Stopwatch.StartNew();
                fixed (float* xy = waterXY) fixed (float* o = waterOut) core.Water(xy, nWater, 1000f, o);
                waterMs = waterMs * 0.9f + (float)ws.Elapsed.TotalMilliseconds * 0.1f;
            }
            if (coverProbe)
            {
                coverProbe = false;
                NRay cr = coverRay; NHit ch;
                core.CastSync(&cr, 1, 1 | 16, ignoreEntity, 7, &ch);
                coveredHits = ch.Hit != 0 ? Math.Min(3, coveredHits + 1) : Math.Max(0, coveredHits - 1);
            }
        }

        private Job NewJob() { int n = freeJobs.Count; if (n == 0) return new Job(); Job j = freeJobs[n - 1]; freeJobs.RemoveAt(n - 1); return j; }
        private void Release(Job j) { if (freeJobs.Count < 32768) freeJobs.Add(j); }

        // ---------------------------------------------------------------- image
        private void ScanFrame(float dt)
        {
            Stopwatch sw = Stopwatch.StartNew();
            frameNo++;
            UpdateWeather(dt);
            UpdateVolumes(dt);

            // nouveaux tirs : motif reel sur [scanT, simT), pose interpolee au temps de chaque tir
            toCast.Clear();
            toCast.AddRange(continuations);
            continuations.Clear();
            int room = Math.Max(0, Math.Min(budget, rayBuf.Length - toCast.Count));
            firings.Clear();
            if (scanning) pattern.Generate(scanT, simT, room, rng, firings);
            double span = Math.Max(1e-6, simT - scanT);
            foreach (Firing f in firings)
            {
                float a = (float)((f.T - scanT) / span);
                Pose fp = Pose.Lerp(prevPose, pose, Math.Max(0f, Math.Min(1f, a)));
                V3 ds = profile.Pattern == PatternKind.Spinning || profile.Pattern == PatternKind.Dome ? ScanPattern.Dir(f.Az, f.El) : ScanPattern.DirFlat(f.Az, f.El);
                Job j = NewJob();
                j.T = f.T; j.Channel = f.Channel; j.Az = f.Az; j.El = f.El;
                j.Ring = profile.Pattern == PatternKind.Spinning ? pattern.Ring[f.Channel] : Math.Min(255, f.Channel);
                j.FirePose = fp; j.Origin = fp.O; j.Dir = fp.DirToWorld(ds).Normalized();
                j.Start = 0f; j.MaxRange = Math.Min(profile.MaxRange, maxCastRange); j.Depth = 0; j.NHits = 0; j.RayStart = j.Origin;
                toCast.Add(j);
            }
            scanT = simT;

            nWater = 0;
            for (int i = 0; i < waterReq.Count && nWater < MaxWaterPerFrame; i++)
            {
                long k = waterReq[i];
                int ix = (int)(k >> 32), iy = unchecked((int)(uint)(k & 0xFFFFFFFFL));
                waterXY[2 * nWater] = ix * WaterCell + WaterCell / 2; waterXY[2 * nWater + 1] = iy * WaterCell + WaterCell / 2;
                nWater++;
            }
            coverRay.Ox = pose.O.X; coverRay.Oy = pose.O.Y; coverRay.Oz = pose.O.Z + 0.3f;
            coverRay.Ex = pose.O.X; coverRay.Ey = pose.O.Y; coverRay.Ez = pose.O.Z + 40f;

            // passe 0 : tirs de l'image ; passes 1-2 : continuations (vitres, feuillage, grillages) dans la meme image
            double nativeMs = 0, managedMs = 0; int cast = 0, lost = 0, passes = 0;
            passMode = 0;
            for (int pass = 0; pass < 3; pass++)
            {
                nCast = Math.Min(toCast.Count, rayBuf.Length);
                if (nCast == 0 && pass > 0) break;
                for (int i = 0; i < nCast; i++)
                {
                    Job j = toCast[i];
                    V3 e = j.Origin + j.Dir * j.MaxRange;
                    rayBuf[i].Ox = j.RayStart.X; rayBuf[i].Oy = j.RayStart.Y; rayBuf[i].Oz = j.RayStart.Z;
                    rayBuf[i].Ex = e.X; rayBuf[i].Ey = e.Y; rayBuf[i].Ez = e.Z;
                }
                Stopwatch tw = Stopwatch.StartNew();
                SHVDN.ScriptDomain.CurrentDomain.ExecuteTaskWithGameThreadTlsContext(task, false);
                nativeMs += tw.Elapsed.TotalMilliseconds;
                passes++;
                if (pass == 0)
                {
                    for (int i = 0; i < nWater; i++) { long k = waterReq[i]; water[k] = waterOut[i]; waterPending.Remove(k); }
                    waterReq.RemoveRange(0, nWater);
                    passMode = 1;
                }
                cast += nCast;
                continuations.Clear();
                Stopwatch pw = Stopwatch.StartNew();
                for (int i = 0; i < nCast; i++)
                {
                    Job j = toCast[i];
                    NHit h = hitBuf[i];
                    if (h.Status == 2) OnResult(j, ref h);
                    else { lost++; Release(j); }
                }
                managedMs += pw.Elapsed.TotalMilliseconds;
                for (int i = nCast; i < toCast.Count; i++) Release(toCast[i]);
                toCast.Clear();
                toCast.AddRange(continuations);
            }
            foreach (Job j in toCast) Finish(j);   // profondeur epuisee
            toCast.Clear(); continuations.Clear();
            taskMs = taskMs * 0.9f + (float)nativeMs * 0.1f;
            secCast += cast; secLost += lost; secReady += cast - lost;

            FlushGpu();
            tickMs = (float)sw.Elapsed.TotalMilliseconds;
            // cout marginal d'un tir (sonde + traitement) separe du cout fixe de l'image (meteo, volumes, taches natives) :
            // diviser tout le temps par le nombre de tirs ferait chuter le budget au plancher (constate en jeu)
            int newShots = Math.Max(1, firings.Count);
            if (cast > 0)
            {
                double marginal = (Math.Max(0.0, nativeMs - 0.25 * passes) + managedMs) * 1000.0 / cast * cast / newShots;
                usPerShot = usPerShot * 0.85f + (float)Math.Max(5.0, marginal) * 0.15f;
                fixedMs = fixedMs * 0.9f + (float)Math.Max(0.0, tickMs - (nativeMs - 0.25 * passes) - managedMs) * 0.1f;
            }
            AdaptBudget();
        }

        private int passMode;
        private float usPerShot = 60f, fixedMs = 1f;
        private const float WaterCell = 32f;
        private const int MaxWaterPerFrame = 4;   // GET_WATER_HEIGHT_NO_WAVES est couteux : quelques cellules par image suffisent
        private float waterMs;
        private long secReady, secLost, secCast;

        private void AdaptBudget()
        {
            if (fixedBudget > 0) { budget = fixedBudget; return; }
            float fps = Game.FPS;
            // station terrestre : le joueur attend a cote du trepied, on accepte une image plus lente pour finir vite
            float ms = tlsActive ? Math.Max(budgetMs, 20f) : budgetMs;
            float target = Math.Max(0.5f, ms - fixedMs) * 1000f / Math.Max(5f, usPerShot);   // tirs que le budget de temps permet
            if (fps > 0f && fps < minFps && !tlsActive) target *= 0.7f;          // le jeu rame : on laisse de la marge
            budget = (int)(budget * 0.8f + target * 0.2f);
            budget = Math.Max(16, Math.Min(maxRays, budget));
        }

        // ---------------------------------------------------------------- traitement d'un impact
        private void OnResult(Job j, ref NHit h)
        {
            if (h.Hit != 0)
            {
                V3 p = new V3(h.X, h.Y, h.Z);
                float range = j.Start + (p - j.RayStart).Length();
                float wh = p.Z < 120f && j.Dir.Z < -1e-3f ? WaterAt(p.X, p.Y) : float.NaN;
                if (!float.IsNaN(wh) && p.Z < wh - 0.15f && j.Origin.Z > wh)
                {
                    float rw = (j.Origin.Z - wh) / -j.Dir.Z;
                    if (rw > j.Start && rw < range) { AddWater(j, rw); Finish(j); return; }
                }
                byte cls;
                if (!matClass.TryGetValue(h.Mat, out cls))
                {
                    cls = Optics.Generic;
                    int c; unknownMat.TryGetValue(h.Mat, out c); unknownMat[h.Mat] = c + 1;
                }
                else { int c; matSeen.TryGetValue(h.Mat, out c); matSeen[h.Mat] = c + 1; }
                V3 n = new V3(h.Nx, h.Ny, h.Nz);
                float cosI = Math.Abs(V3.Dot(j.Dir, n));
                if (cosI > 1f) cosI = 1f;
                if (snowGround && n.Z > 0.7f && (cls == Optics.Asphalt || cls == Optics.Concrete || cls == Optics.Soil || cls == Optics.Grass || cls == Optics.SandDry
                    || cls == Optics.Gravel || cls == Optics.Stone || cls == Optics.LanePaint || cls == Optics.RoofDark || cls == Optics.Tile)) cls = Optics.Snow;
                Surface s = Surface.Make(range, cosI, cls);
                s.Outdoor = !weather.Covered;
                if (h.Ent != 0) Decorate(ref s, h.Ent, p);
                if (j.NHits < j.Hits.Length) j.Hits[j.NHits++] = s;
                Optic o = Optics.Table[cls];
                // une seule traversee (vitre, feuillage, grillage) : chaque sonde coute 30-130 us dans le moteur (mesure en jeu)
                bool through = (o.Transmit > 0f || o.Porosity > 0f) && s.KindOverride != Kind.Ego && j.Depth < 1 && j.NHits < j.Hits.Length && range < j.MaxRange - 1f;
                if (through)
                {
                    j.Depth++;
                    j.Start = range + (o.Porosity > 0.3f ? 0.35f : 0.04f);
                    j.RayStart = j.Origin + j.Dir * j.Start;
                    continuations.Add(j);
                    return;
                }
                Finish(j);
                return;
            }
            // aucun impact : le rayon traverse-t-il la mer ?
            if (j.Dir.Z < -1e-3f && j.Origin.Z > 0f)
            {
                float t0 = j.Origin.Z / -j.Dir.Z;
                if (t0 > j.Start && t0 < j.MaxRange)
                {
                    V3 q = j.Origin + j.Dir * t0;
                    float wh = WaterAt(q.X, q.Y);
                    if (!float.IsNaN(wh))
                    {
                        float rw = (j.Origin.Z - wh) / -j.Dir.Z;
                        if (rw > j.Start && rw < j.MaxRange) AddWater(j, rw);
                    }
                }
            }
            Finish(j);
        }

        private void AddWater(Job j, float rw)
        {
            // surface libre : normale verticale + houle (pente ~3 deg)
            float th = (float)Math.Acos(Math.Min(1f, Math.Abs(j.Dir.Z))) + rng.Gauss() * 0.05f;
            Surface s = Surface.Make(rw, (float)Math.Abs(Math.Cos(th)), Optics.Water);
            s.KindOverride = Kind.Water;
            if (j.NHits < j.Hits.Length) j.Hits[j.NHits++] = s; else j.Hits[j.Hits.Length - 1] = s;
        }

        private float WaterAt(float x, float y)
        {
            long k = ((long)(int)Math.Floor(x / WaterCell) << 32) | unchecked((uint)(int)Math.Floor(y / WaterCell));
            float h;
            if (water.TryGetValue(k, out h)) return h;
            if (!waterPending.Contains(k) && waterPending.Count < 256) { waterPending.Add(k); waterReq.Add(k); }
            return float.NaN;
        }

        private void Decorate(ref Surface s, int handle, V3 hit)
        {
            if (handle == egoVehicle || handle == egoPed) { s.KindOverride = Kind.Ego; return; }
            EntInfo e;
            if (!ents.TryGetValue(handle, out e) || frameNo - e.Stamp > 120)
            {
                e = new EntInfo();
                e.Stamp = frameNo;
                e.Type = Function.Call<int>(Hash.GET_ENTITY_TYPE, handle);
                Entity ent = Entity.FromHandle(handle);
                if (e.Type == 2)
                {
                    Vehicle v = ent as Vehicle;
                    if (v != null)
                    {
                        float sm; e.Rho = Optics.PaintRho((int)v.Mods.PrimaryColor, out sm); e.SpecMul = sm;
                        e.Emergency = v.ClassType == VehicleClass.Emergency;
                        Vector3 mn, mx; v.Model.GetDimensions(out mn, out mx);
                        e.MinY = mn.Y; e.MaxY = mx.Y; e.MinZ = mn.Z;
                    }
                }
                else if (e.Type == 1)
                {
                    uint x = (uint)handle * 2654435761u;
                    e.Rho = 0.12f + 0.43f * ((x >> 8) & 1023) / 1023f;   // vetements : du noir au blanc
                }
                else if (e.Type == 3 && ent != null) e.RetroProp = retroModels.Contains(unchecked((uint)ent.Model.Hash));
                if (ents.Count > 512) ents.Clear();
                ents[handle] = e;
            }
            if (e.Type == 2)
            {
                if (s.Cls == Optics.CarPaint) { s.Rho = e.Rho; s.SpecMul = e.SpecMul; if (e.Emergency) s.Retro += 6f; }
                if (s.Cls == Optics.CarPaint || s.Cls == Optics.CarPlastic)
                {
                    // plaques d'immatriculation et catadioptres : film retroreflechissant
                    Entity ent = Entity.FromHandle(handle);
                    if (ent != null)
                    {
                        Vector3 l = ent.GetPositionOffset(G(hit));
                        if (Math.Abs(l.X) < 0.32f && (l.Y > e.MaxY - 0.3f || l.Y < e.MinY + 0.3f) && l.Z > e.MinZ + 0.25f && l.Z < e.MinZ + 0.85f) { s.Retro += 40f; s.Rho = 0.7f; }
                    }
                }
            }
            else if (e.Type == 1 && s.Cls == Optics.Body) s.Rho = e.Rho;
            else if (e.Type == 3 && e.RetroProp) { s.Cls = Optics.Sign; s.Rho = -1f; }
            if (profile.Fmcw && e.Type != 3)
            {
                if (e.VelFrame != frameNo) { e.Vel = V(Function.Call<Vector3>(Hash.GET_ENTITY_VELOCITY, handle)); e.VelFrame = frameNo; }
                s.Vel = e.Vel;
            }
        }

        private void Finish(Job j)
        {
            ShotCtx c = new ShotCtx();
            c.Origin = j.Origin; c.Dir = j.Dir; c.SensorVel = sensorVel; c.T = j.T; c.Ring = j.Ring; c.Channel = j.Channel; c.Az = j.Az;
            c.MaxRange = j.MaxRange;
            int ch = Math.Min(j.Channel, phys.ChGain.Length - 1);
            c.Gain = phys.ChGain[ch]; c.Bias = phys.ChBias[ch];
            RingEdge edge = edges[profile.Pattern == PatternKind.Spinning || profile.Pattern == PatternKind.Raster ? Math.Min(j.Channel, edges.Length - 1) : 0];
            int n = phys.Shot(ref c, j.NHits > 0 ? j.Hits : noHits, j.NHits, vols, nVols, returnMode, edge, rng, ptBuf, ptBuf.Length, stats);
            for (int i = 0; i < n; i++) Output(ptBuf[i], j);
            Release(j);
        }

        // ---------------------------------------------------------------- sorties
        private void Output(LidarPoint p, Job j)
        {
            if (p.Kind == Kind.Ego && !showEgo) { secEgo++; return; }
            secPoints++;
            long idx = SweepOf(j);
            if (rec != null && idx == sweepIdx)
            {
                SensorSample s; V3 q = j.FirePose.ToSensor(p.World);
                s.X = q.X; s.Y = q.Y; s.Z = q.Z; s.Time = (float)(j.T - sweepStartT); s.Intensity = p.Intensity; s.Ret = p.Ret; s.Kind = p.Kind; s.Ring = p.Ring;
                sweepSamples.Add(s);
            }
            PanelWrite(j, p);
            if (!deskew && profile.Pattern != PatternKind.Dome) { rawHold.Add(p); rawPose.Add(j.FirePose); return; }
            Publish(p);
        }

        private void Publish(LidarPoint p)
        {
            p.T = (float)simT;
            NPoint n = Core.Pack(p);
            gpuBatch.Add(n);
            mirror[(int)(mirrorTotal % mirror.Length)] = n; mirrorTotal++;
            if (rec != null) rec.Map(p);
        }

        private NPoint[] gpuArr = new NPoint[8192];

        private unsafe void FlushGpu()
        {
            int n = gpuBatch.Count;
            if (n == 0) return;
            if (gpuArr.Length < n) gpuArr = new NPoint[n * 2];
            gpuBatch.CopyTo(gpuArr);
            fixed (NPoint* pp = gpuArr) core.Points(pp, n);
            gpuBatch.Clear();
        }

        private double SweepPeriod()
        {
            if (profile.Pattern == PatternKind.Spinning) return 1.0 / profile.RotHz;
            if (profile.Pattern == PatternKind.Dome) return 1.0;
            return 0.1;
        }

        /// <summary>Balayage auquel appartient un tir, d'apres SON instant de tir (pas l'image) ; le premier tir d'un nouveau
        /// balayage clot le precedent : sortie brute posee sur la pose de FIN (comme un pilote sans IMU) + enregistrement.</summary>
        private long SweepOf(Job j)
        {
            double period = SweepPeriod();
            long idx = (long)Math.Floor(j.T / period);
            if (idx <= sweepIdx) return idx;
            if (sweepIdx >= 0)
            {
                Pose end = j.FirePose;
                for (int i = 0; i < rawHold.Count; i++)
                {
                    LidarPoint p = rawHold[i];
                    p.World = end.ToWorld(rawPose[i].ToSensor(p.World));
                    Publish(p);
                }
                if (rec != null) rec.Sweep(sweepSamples, idx * period, end);
            }
            rawHold.Clear(); rawPose.Clear(); sweepSamples.Clear();
            sweepIdx = idx;
            sweepStartT = idx * period;
            return idx;
        }
    }

    /// <summary>Session d'enregistrement : PCD par balayage (repere capteur), trajectoire TUM, carte PLY (repere monde).
    /// Toutes les ecritures disque passent par un fil dedie : le fil du script (donc l'image du jeu) n'attend jamais le disque.</summary>
    internal sealed class Recorder : IDisposable
    {
        public readonly string Dir;
        private readonly StreamWriter tum;
        private readonly PlyStream map;
        private readonly System.Collections.Concurrent.BlockingCollection<Action> work = new System.Collections.Concurrent.BlockingCollection<Action>(4096);
        private readonly System.Threading.Thread worker;
        private List<LidarPoint> mapBatch = new List<LidarPoint>(4096);
        public int Frames; public long Points;
        public readonly DateTime Started = DateTime.Now;
        public Recorder(string root, SensorProfile p, Pose start, string meta)
        {
            Dir = Path.Combine(root, DateTime.Now.ToString("yyyyMMdd_HHmmss") + "_" + p.Id);
            Directory.CreateDirectory(Path.Combine(Dir, "balayages"));
            tum = new StreamWriter(Path.Combine(Dir, "trajectoire_tum.txt"));
            tum.WriteLine("# temps x y z qx qy qz qw  (pose capteur en fin de balayage, monde GTA en metres)");
            map = new PlyStream(Path.Combine(Dir, "carte_monde.ply"), start.O);
            File.WriteAllText(Path.Combine(Dir, "capteur.txt"), meta);
            worker = new System.Threading.Thread(() => { foreach (Action a in work.GetConsumingEnumerable()) { try { a(); } catch { } } });
            worker.IsBackground = true; worker.Name = "LidarV enregistrement";
            worker.Start();
        }
        public void Sweep(List<SensorSample> s, double t, Pose end)
        {
            FlushMap();
            if (s.Count == 0) return;
            List<SensorSample> copy = new List<SensorSample>(s);
            string path = Path.Combine(Dir, "balayages", Frames.ToString("000000") + ".pcd");
            string line = CloudWriter.TumLine(t, end);
            work.TryAdd(() => { CloudWriter.WritePcd(path, copy); tum.WriteLine(line); });
            Frames++; Points += s.Count;
        }
        public void Map(LidarPoint p) { mapBatch.Add(p); if (mapBatch.Count >= 4096) FlushMap(); }
        private void FlushMap()
        {
            if (mapBatch.Count == 0) return;
            List<LidarPoint> b = mapBatch; mapBatch = new List<LidarPoint>(4096);
            work.TryAdd(() => { foreach (LidarPoint p in b) map.Add(p); });
        }
        public void Dispose()
        {
            FlushMap();
            work.CompleteAdding();
            worker.Join(15000);
            tum.Dispose(); map.Dispose();
        }
    }
}

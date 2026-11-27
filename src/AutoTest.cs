// LiDAR V : banc d'essai automatique EN JEU ([TestAuto] Actif = true dans LidarV.ini).
// Enchaine capteurs, vues, meteo, nuit, neige, distorsion de mouvement, cartographie, enregistrement et station terrestre,
// avec une capture d'ecran GPU (BMP) et une ligne de mesures par etape dans scripts\LidarV.log.
// Le joueur est invincible pendant le test ; meteo, heure et horloge sont restaurees a la fin. Ne tourne qu'une fois par session.
using System;
using System.Collections.Generic;
using System.IO;
using GTA;
using GTA.Math;
using GTA.Native;

namespace LidarV
{
    public sealed partial class LidarScript
    {
        private sealed class AtStep
        {
            public string Name; public float Dur; public Action Begin; public bool Capture; public Func<bool> Done;
            public AtStep(string n, float d, Action b) { Name = n; Dur = d; Begin = b; Capture = true; }
        }

        private bool autoTest;
        private int atStep = -1;
        private float atT;
        private string atDir;
        private Vehicle atCar;
        private int atHour, atMinute;
        private List<AtStep> atSteps;

        private void AutoTestTick(float dt)
        {
            if (!autoTest || dt <= 0f || dt > 0.5f) return;
            Ped me = Game.Player.Character;
            if (me == null || !me.Exists() || Game.IsPaused || Game.IsCutsceneActive) return;
            atT += dt;
            if (atStep < 0)
            {
                if (atT < 15f) return;                 // le monde finit de se charger autour du joueur
                try { Bench(); } catch (Exception e) { Log("BENCH : " + e.Message); }
                BuildAutoTest();
                atStep = 0; atT = 0f;
                RunBegin(atSteps[0]);
                return;
            }
            if (atStep >= atSteps.Count) return;
            AtStep s = atSteps[atStep];
            bool done = s.Done != null ? (s.Done() || atT > s.Dur) : atT >= s.Dur;
            if (!done) return;
            if (s.Capture && core != null) core.Capture(Path.Combine(atDir, s.Name + ".bmp"));
            Log("AUTOTEST " + s.Name + " | " + StatsLine());
            atStep++; atT = 0f;
            if (atStep < atSteps.Count) RunBegin(atSteps[atStep]);
            else { autoTest = false; Log("AUTOTEST FIN : captures dans " + atDir); }
        }

        private void RunBegin(AtStep s)
        {
            Log("AUTOTEST debut " + s.Name);
            try { if (s.Begin != null) s.Begin(); }
            catch (Exception e) { Log("AUTOTEST " + s.Name + " : " + e.Message); }
        }

        private void SetWeatherNow(string name) { Function.Call(Hash.SET_WEATHER_TYPE_NOW_PERSIST, name); weatherT = 0f; }
        // SET_CLOCK_TIME seul ne suffit pas si un autre mod gele l'heure (Menyoo pause_clock) : la surcharge reseau est prioritaire
        private void Clock(int h, int m) { Function.Call(Hash.SET_CLOCK_TIME, h, m, 0); Function.Call(Hash.NETWORK_OVERRIDE_CLOCK_TIME, h, m, 0); weatherT = 0f; }
        private void Sensor(string id) { sensorId = id; tlsActive = false; SetupSensor(Profiles.ById(id)); }

        private void BuildAutoTest()
        {
            atDir = Path.GetFullPath(Path.Combine(@"scripts\LidarV\TestAuto", DateTime.Now.ToString("yyyyMMdd_HHmmss")));
            Directory.CreateDirectory(atDir);
            atHour = Function.Call<int>(Hash.GET_CLOCK_HOURS); atMinute = Function.Call<int>(Hash.GET_CLOCK_MINUTES);
            Ped me = Game.Player.Character;
            atSteps = new List<AtStep>
            {
                new AtStep("01_vlp16_a_pied_jour", 7f, () =>
                {
                    Function.Call(Hash.SET_PLAYER_INVINCIBLE, Game.Player.Handle, true);
                    SetWeatherNow("EXTRASUNNY"); Clock(13, 0);
                    viewMode = 1; colorMode = 0; decay = 1f; deskew = true; returnMode = ReturnMode.Strongest; sensorId = "VLP16";
                    if (!enabled) Toggle(); else Sensor("VLP16");
                }),
                new AtStep("02_vlp16_en_voiture", 12f, () => Drive(me)),
                new AtStep("03_superposition_alignement", 3f, () => { viewMode = 0; }),
                new AtStep("04_couleur_hauteur", 3f, () => { viewMode = 1; colorMode = 1; }),
                new AtStep("05_ouster_os1_128", 5f, () => { colorMode = 0; Sensor("OS1"); }),
                new AtStep("06_velodyne_hdl64", 5f, () => Sensor("HDL64")),
                new AtStep("07_livox_rosace", 5f, () => { decay = 2f; Sensor("MID40"); }),
                new AtStep("08_fmcw_doppler", 5f, () => { decay = 1f; colorMode = 5; Sensor("FMCW"); }),
                new AtStep("09_orage_type_echo", 12f, () => { colorMode = 4; Sensor("VLP16"); SetWeatherNow("THUNDER"); }),
                new AtStep("10_brouillard", 10f, () => SetWeatherNow("FOGGY")),
                new AtStep("11_nuit_claire", 7f, () => { colorMode = 0; SetWeatherNow("CLEAR"); Clock(1, 0); }),
                new AtStep("12_neige", 10f, () => SetWeatherNow("XMAS")),
                new AtStep("13_sans_compensation", 6f, () => { SetWeatherNow("EXTRASUNNY"); Clock(13, 0); deskew = false; decay = 2f; }),
                new AtStep("14_double_retour", 4f, () => { deskew = true; decay = 1f; returnMode = ReturnMode.Dual; colorMode = 4; }),
                new AtStep("15_cartographie", 15f, () => { returnMode = ReturnMode.Strongest; colorMode = 1; decay = 1e9f; if (rec == null) ToggleRecord(); }),
                new AtStep("16_arret", 7f, () =>
                {
                    Snapshot();
                    if (rec != null) ToggleRecord();
                    if (atCar != null && atCar.Exists())
                    {
                        Function.Call(Hash.CLEAR_PED_TASKS, me.Handle);
                        Function.Call(Hash.TASK_VEHICLE_TEMP_ACTION, me.Handle, atCar.Handle, 1, 3000);
                    }
                    decay = 1f; colorMode = 0;
                }),
                new AtStep("17_station_terrestre", 60f, () =>
                {
                    if (me.IsInVehicle()) Function.Call(Hash.TASK_LEAVE_VEHICLE, me.Handle, me.CurrentVehicle.Handle, 16);
                    tlsRes = 1f;
                    StartTlsWhenOnFoot = true;
                }),
                new AtStep("18_fin", 1f, () =>
                {
                    Function.Call(Hash.CLEAR_WEATHER_TYPE_PERSIST);
                    SetWeatherNow("EXTRASUNNY"); Function.Call(Hash.CLEAR_WEATHER_TYPE_PERSIST);
                    Function.Call(Hash.NETWORK_CLEAR_CLOCK_TIME_OVERRIDE); Function.Call(Hash.SET_CLOCK_TIME, atHour, atMinute, 0); weatherT = 0f;
                    Function.Call(Hash.SET_PLAYER_INVINCIBLE, Game.Player.Handle, false);
                    if (atCar != null && atCar.Exists()) atCar.MarkAsNoLongerNeeded();
                    decay = 1f; viewMode = 1; colorMode = 0;
                }),
            };
            atSteps[16].Done = () => tlsDoneOnce;
            atSteps[17].Capture = false;
            Log("AUTOTEST demarre : " + atSteps.Count + " etapes, captures dans " + atDir);
        }

        private bool StartTlsWhenOnFoot, tlsDoneOnce;

        /// <summary>Mesure en jeu du cout d'une sonde synchrone selon les types de collision et la longueur du rayon.</summary>
        private void Bench()
        {
            if (!InitEngine()) return;
            Ped me = Game.Player.Character;
            V3 o = V(me.Position) + new V3(0f, 0f, 1.2f);
            Rng r = new Rng(77);
            int[] flagSets = { 1, 1 | 2 | 16, 1 | 2 | 16 | 64, 1 | 2 | 8 | 16 | 64, 1 | 2 | 4 | 8 | 16 | 64, 1 | 2 | 8 | 16 | 64 | 128, 1 | 2 | 8 | 16 | 64 | 256, 479, 511 };
            float[] lens = { 30f, 100f, 300f };
            const int N = 128;
            ignoreEntity = me.Handle;
            foreach (int opt in new[] { 0, 7 })
                foreach (int fl in flagSets)
                    foreach (float len in lens)
                    {
                        if (opt == 7 && fl != 479) continue;
                        for (int i = 0; i < N; i++)
                        {
                            float az = r.Float() * 6.2831853f, el = r.Range(-0.35f, 0.2f);
                            V3 d = ScanPattern.Dir(az, el), e = o + d * len;
                            rayBuf[i].Ox = o.X; rayBuf[i].Oy = o.Y; rayBuf[i].Oz = o.Z; rayBuf[i].Ex = e.X; rayBuf[i].Ey = e.Y; rayBuf[i].Ez = e.Z;
                        }
                        nCast = N; benchFlags = fl; benchOptions = opt; passMode = 2;
                        System.Diagnostics.Stopwatch sw = System.Diagnostics.Stopwatch.StartNew();
                        SHVDN.ScriptDomain.CurrentDomain.ExecuteTaskWithGameThreadTlsContext(task, false);
                        double us = sw.Elapsed.TotalMilliseconds * 1000.0 / N;
                        int hits = 0, ok = 0; for (int i = 0; i < N; i++) { if (hitBuf[i].Status == 2) ok++; if (hitBuf[i].Hit != 0) hits++; }
                        Log(string.Format(System.Globalization.CultureInfo.InvariantCulture, "BENCH options={0} flags={1} longueur={2}m : {3:0.0} us/sonde, impacts {4}/{5}, ok {6}", opt, fl, len, us, hits, N, ok));
                    }
            // cout fixe par image (attente du monde physique) vs cout par sonde
            foreach (int n in new[] { 1, 8, 32, 128, 512 })
            {
                double tot = 0; int frames = 8;
                for (int f = 0; f < frames; f++)
                {
                    for (int i = 0; i < n; i++)
                    {
                        float az = r.Float() * 6.2831853f, el = r.Range(-0.35f, 0.2f);
                        V3 d = ScanPattern.Dir(az, el), e = o + d * 100f;
                        rayBuf[i].Ox = o.X; rayBuf[i].Oy = o.Y; rayBuf[i].Oz = o.Z; rayBuf[i].Ex = e.X; rayBuf[i].Ey = e.Y; rayBuf[i].Ez = e.Z;
                    }
                    nCast = n; benchFlags = 479; benchOptions = 0; passMode = 2;
                    System.Diagnostics.Stopwatch sw = System.Diagnostics.Stopwatch.StartNew();
                    SHVDN.ScriptDomain.CurrentDomain.ExecuteTaskWithGameThreadTlsContext(task, false);
                    tot += sw.Elapsed.TotalMilliseconds;
                    Wait(0);
                }
                Log(string.Format(System.Globalization.CultureInfo.InvariantCulture, "BENCH2 sync {0} sondes/image : {1:0.00} ms/image ({2:0.0} us/sonde)", n, tot / frames, tot * 1000.0 / frames / n));
            }
            // capacite de la reserve asynchrone
            for (int round = 0; round < 4; round++)
            {
                for (int i = 0; i < 256; i++)
                {
                    float az = r.Float() * 6.2831853f, el = r.Range(-0.35f, 0.2f);
                    V3 d = ScanPattern.Dir(az, el), e = o + d * 100f;
                    rayBuf[i].Ox = o.X; rayBuf[i].Oy = o.Y; rayBuf[i].Oz = o.Z; rayBuf[i].Ex = e.X; rayBuf[i].Ey = e.Y; rayBuf[i].Ez = e.Z;
                }
                nCast = 256; benchFlags = 479; benchOptions = 0; passMode = 3;
                System.Diagnostics.Stopwatch sw = System.Diagnostics.Stopwatch.StartNew();
                SHVDN.ScriptDomain.CurrentDomain.ExecuteTaskWithGameThreadTlsContext(task, false);
                double ms = sw.Elapsed.TotalMilliseconds;
                int st = benchStarted;
                int ready = 0, frames = 0;
                while (ready < st && frames < 10)
                {
                    Wait(0); frames++;
                    nCast = st; passMode = 4;
                    SHVDN.ScriptDomain.CurrentDomain.ExecuteTaskWithGameThreadTlsContext(task, false);
                    ready = 0; for (int i = 0; i < st; i++) if (hitBuf[i].Status == 2 || hitBuf[i].Status == 0) ready++;
                }
                Log(string.Format(System.Globalization.CultureInfo.InvariantCulture, "BENCH2 async : {0}/256 lances en {1:0.00} ms, resultats en {2} image(s)", st, ms, frames));
                Wait(0);
            }
            passMode = 0; nCast = 0;
        }

        private void AutoTlsTick()
        {
            if (!StartTlsWhenOnFoot) return;
            Ped me = Game.Player.Character;
            if (me.IsInVehicle()) return;
            StartTlsWhenOnFoot = false;
            StartTls();
        }

        private void Drive(Ped me)
        {
            Vehicle v = me.IsInVehicle() ? me.CurrentVehicle : null;
            if (v == null)
            {
                Vector3 at = me.Position; float heading = me.Heading;
                using (OutputArgument p = new OutputArgument(), h = new OutputArgument())
                    if (Function.Call<bool>(Hash.GET_CLOSEST_VEHICLE_NODE_WITH_HEADING, at.X, at.Y, at.Z, p, h, 1, 3f, 0)) { at = p.GetResult<Vector3>(); heading = h.GetResult<float>(); }
                Model m = new Model("sultan");
                if (!m.Request(3000)) { Log("AUTOTEST : modele sultan indisponible"); return; }
#pragma warning disable 618   // obsolete in SHVDN nightly, but the only spawn API SHVDN Enhanced has
                v = World.CreateVehicle(m, at + new Vector3(0f, 0f, 0.5f), heading);   // World.Create*: present in SHVDN nightly and SHVDN Enhanced
#pragma warning restore 618
                m.MarkAsNoLongerNeeded();
                if (v == null) { Log("AUTOTEST : vehicule non cree"); return; }
                me.SetIntoVehicle(v, VehicleSeat.Driver);
            }
            atCar = v;
            Function.Call(Hash.TASK_VEHICLE_DRIVE_WANDER, me.Handle, v.Handle, 16f, 786603);
        }
    }
}

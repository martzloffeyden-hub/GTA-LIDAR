// LiDAR V : simulateur de capteurs LiDAR reels pour GTA V (SHVDN 3).
// Ctrl+Alt+I : capteur on/off   Ctrl+Alt+O : menu   Ctrl+Alt+U : capture instantanee (PLY)
// Physique : LidarRules.cs (teste hors jeu). Sondes et rendu GPU : LidarCore (C++, scripts\LidarV\LidarCore.native).
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows.Forms;
using GTA;
using GTA.Math;
using GTA.Native;
using GTA.UI;
using LemonUI;
using LemonUI.Menus;
using Font = GTA.UI.Font;

namespace LidarV
{
    public sealed partial class LidarScript : Script
    {
        private const string IniPath = @"scripts\LidarV.ini", LogPath = @"scripts\LidarV.log";
        private static readonly CultureInfo Fr = CultureInfo.GetCultureInfo("fr-FR");

        // ---------------------------------------------------------------- reglages (LidarV.ini)
        private Keys keyToggle = Keys.Control | Keys.Alt | Keys.I, keyMenu = Keys.Control | Keys.Alt | Keys.O, keySnap = Keys.Control | Keys.Alt | Keys.U;
        private string sensorId = "VLP16";
        private ReturnMode returnMode = ReturnMode.Strongest;
        private bool deskew = true, showEgo, showPuck = true, hudOn = true, panelOn = true, roundPts = true, startActive;
        private bool weatherOn = true, sunOn = true, edgesOn = true, bloomOn = true;
        private int viewMode = 1, colorMode = 0, capacity = 524288, viewLatency = 1, serial = 1;
        private float decay = 2f, pointPx = 3f, alphaBase = 0.92f, dimSensor = 0.88f, mountExtra, maxCastRange = 300f;
        private int fixedBudget, maxRays = 6000, probeFlags = 219, probeOptions = 0;   // 1 carte, 2 vehicules, 8 ragdolls, 16 objets, 64 vitres, 128 rivieres
        private float budgetMs = 3.0f, minFps = 20f, tlsRes = 0.36f;
        private string captureDir = @"scripts\LidarV\Captures";
        private float hudX = 14f, hudY = 34f;

        // ---------------------------------------------------------------- etat
        private bool enabled, scanning, gpuOk, failed;
        private bool tlsActive; private Pose tlsPose; private Prop tripod; private string profileBeforeTls;
        private float statT, logT;
        private long secPoints, secEgo, lastShots, lastDropped;
        private float ptsPerSec, shotsPerSec, dropPct, egoPerSec, readyPct;
        private string hudText = "";

        private readonly ObjectPool pool = new ObjectPool();
        private NativeMenu menu;
        private NativeListItem<string> liSensor, liView, liColor, liMode, liDecay, liSize, liBudget, liTls;
        private NativeCheckboxItem cbDeskew, cbPanel, cbWeather, cbSun, cbEdges, cbBloom, cbEgo, cbFoliage;
        private NativeItem itRecord, itSnap, itTls, itClear;
        private HudTexture hudTex;

        private static readonly string[] ViewNames = { "Superposition", "Vue capteur", "Masque" };
        private static readonly string[] ColorNames = { "Reflectivite (intensite)", "Hauteur", "Distance", "Canal (anneau)", "Type d'echo", "Doppler (FMCW)", "Materiau", "Phosphore" };
        private static readonly string[] ModeNames = { "Le plus fort", "Dernier", "Premier", "Double (fort + dernier)" };
        private static readonly float[] DecayValues = { 0.1f, 0.25f, 0.5f, 1f, 2f, 5f, 1e9f };
        private static readonly string[] DecayNames = { "0,1 s", "0,25 s", "0,5 s", "1 s", "2 s", "5 s", "Cartographie (infini)" };
        private static readonly string[] SizeNames = { "1", "2", "3", "4", "6" };
        private static readonly string[] BudgetNames = { "2 ms / image", "4 ms / image", "8 ms / image", "16 ms / image (qualite max)" };
        private static readonly float[] BudgetValues = { 2f, 4f, 8f, 16f };
        private static readonly string[] TlsNames = { "1 deg", "0,5 deg", "0,36 deg", "0,2 deg" };
        private static readonly float[] TlsValues = { 1f, 0.5f, 0.36f, 0.2f };

        public LidarScript()
        {
            Interval = 0;
            ReadConfig();
            BuildMenu();
            Tick += OnTick;
            KeyDown += OnKeyDown;
            Aborted += OnAborted;
            Log("Demarre. Activer " + keyToggle + ", menu " + keyMenu + ", capture " + keySnap);
        }

        private void ReadConfig()
        {
            try
            {
                ScriptSettings c = ScriptSettings.Load(IniPath);
                keyToggle = ReadKeys(c, "Touches", "Activer", keyToggle);
                keyMenu = ReadKeys(c, "Touches", "Menu", keyMenu);
                keySnap = ReadKeys(c, "Touches", "Capture", keySnap);
                sensorId = c.GetValue("Capteur", "Modele", sensorId);
                returnMode = (ReturnMode)Clamp(Array.IndexOf(new[] { "Strongest", "Last", "First", "Dual" }, c.GetValue("Capteur", "ModeRetour", "Strongest")), 0, 3);
                deskew = c.GetValue("Capteur", "CompensationMouvement", true);
                serial = c.GetValue("Capteur", "NumeroSerie", 1);
                mountExtra = Clamp(c.GetValue("Capteur", "HauteurMontageSupp", 0f), -0.5f, 3f);
                showPuck = c.GetValue("Capteur", "CapteurVisible", true);
                startActive = c.GetValue("Capteur", "ActifAuDemarrage", false);
                viewMode = Clamp(Array.IndexOf(new[] { "Superposition", "VueCapteur", "Masque" }, c.GetValue("Affichage", "Vue", "VueCapteur")), 0, 2);
                colorMode = Clamp(c.GetValue("Affichage", "Couleurs", 0), 0, 7);
                decay = Clamp(c.GetValue("Affichage", "Remanence", 2f), 0.05f, 1e9f);
                pointPx = Clamp(c.GetValue("Affichage", "TaillePoint", 3f), 1f, 12f);
                alphaBase = Clamp(c.GetValue("Affichage", "Opacite", 0.92f), 0.1f, 1f);
                dimSensor = Clamp(c.GetValue("Affichage", "VoileVueCapteur", 0.88f), 0f, 1f);
                panelOn = c.GetValue("Affichage", "ImageDistance", true);
                hudOn = c.GetValue("Affichage", "Hud", true);
                roundPts = c.GetValue("Affichage", "PointsRonds", true);
                showEgo = c.GetValue("Affichage", "PointsDuPorteur", false);
                viewLatency = Clamp(c.GetValue("Affichage", "LatenceVue", 1), 0, 4);
                capacity = Clamp(c.GetValue("Affichage", "CapacitePoints", 524288), 65536, 2097152);
                hudX = c.GetValue("Affichage", "HudX", hudX); hudY = c.GetValue("Affichage", "HudY", hudY);
                weatherOn = c.GetValue("Physique", "Meteo", true);
                sunOn = c.GetValue("Physique", "Soleil", true);
                edgesOn = c.GetValue("Physique", "PixelsMixtes", true);
                bloomOn = c.GetValue("Physique", "HaloRetroreflecteurs", true);
                string b = c.GetValue("Performance", "Rayons", "Auto");
                int fb; fixedBudget = int.TryParse(b, out fb) ? Clamp(fb, 50, 16000) : 0;
                budgetMs = Clamp(c.GetValue("Performance", "BudgetMs", 4f), 0.5f, 20f);
                maxRays = Clamp(c.GetValue("Performance", "MaxRayonsParImage", 6000), 100, 16000);
                minFps = Clamp(c.GetValue("Performance", "IpsMin", 20f), 0f, 120f);
                probeFlags = c.GetValue("Performance", "FlagsSondes", 219);
                probeOptions = c.GetValue("Performance", "OptionsSondes", 0);
                maxCastRange = Clamp(c.GetValue("Performance", "PorteeMaxLancer", 300f), 50f, 600f);
                tlsRes = Clamp(c.GetValue("ScannerTerrestre", "ResolutionDeg", 0.36f), 0.1f, 2f);
                captureDir = c.GetValue("Capture", "Dossier", captureDir);
                autoTest = c.GetValue("TestAuto", "Actif", false);
            }
            catch (Exception e) { Log("INI illisible, valeurs par defaut : " + e.Message); }
        }

        private static int Clamp(int v, int a, int b) { return v < a ? a : v > b ? b : v; }
        private static float Clamp(float v, float a, float b) { return v < a ? a : v > b ? b : v; }

        private Keys ReadKeys(ScriptSettings c, string section, string name, Keys fallback)
        {
            string raw = c.GetValue(section, name, "");
            if (string.IsNullOrEmpty(raw)) return fallback;
            try { return (Keys)Enum.Parse(typeof(Keys), raw.Replace("+", ",").Replace("Ctrl", "Control"), true); }
            catch { Log("Touche invalide " + name + " = " + raw); return fallback; }
        }

        // ---------------------------------------------------------------- menu
        private void BuildMenu()
        {
            menu = new NativeMenu("LiDAR V", "Simulateur de capteur");
            string[] names = new string[Profiles.All.Length];
            for (int i = 0; i < names.Length; i++) names[i] = Profiles.All[i].Name;
            liSensor = new NativeListItem<string>("Capteur", names);
            liSensor.SelectedIndex = Math.Max(0, Array.IndexOf(names, Profiles.ById(sensorId).Name));
            liView = new NativeListItem<string>("Affichage", ViewNames); liView.SelectedIndex = viewMode;
            liColor = new NativeListItem<string>("Couleurs", ColorNames); liColor.SelectedIndex = colorMode;
            liMode = new NativeListItem<string>("Mode de retour", ModeNames); liMode.SelectedIndex = (int)returnMode;
            liDecay = new NativeListItem<string>("Remanence", DecayNames); liDecay.SelectedIndex = NearestDecay(decay);
            liSize = new NativeListItem<string>("Taille des points", SizeNames); liSize.SelectedIndex = Math.Max(0, Array.IndexOf(SizeNames, ((int)pointPx).ToString()));
            liBudget = new NativeListItem<string>("Temps de calcul par image", "Chaque tir est une vraie sonde de collision GTA (~30-80 us) : plus de temps = nuage plus dense, IPS plus bas.", BudgetNames);
            { int bi = 0; for (int i = 1; i < BudgetValues.Length; i++) if (Math.Abs(BudgetValues[i] - budgetMs) < Math.Abs(BudgetValues[bi] - budgetMs)) bi = i; liBudget.SelectedIndex = bi; }
            cbDeskew = new NativeCheckboxItem("Compensation de mouvement (IMU)", "Sans : chaque balayage est pose sur la pose de FIN (distorsion reelle d'un capteur qui roule).", deskew);
            cbPanel = new NativeCheckboxItem("Image de distance", "Image brute canal x azimut, comme Ouster Studio / VeloView.", panelOn);
            cbWeather = new NativeCheckboxItem("Meteo (attenuation, gouttes, brouillard, projections)", weatherOn);
            cbSun = new NativeCheckboxItem("Soleil (bruit de fond, eblouissement)", sunOn);
            cbEdges = new NativeCheckboxItem("Pixels mixtes (empreinte du faisceau)", edgesOn);
            cbBloom = new NativeCheckboxItem("Halo des retroreflecteurs", bloomOn);
            cbEgo = new NativeCheckboxItem("Afficher les points du porteur", showEgo);
            cbFoliage = new NativeCheckboxItem("Feuillage detaille (couteux)", "Ajoute les volumes de vegetation de GTA aux sondes : feuillage plus fidele, environ 2 fois moins de tirs par image.", (probeFlags & 256) != 0);
            itRecord = new NativeItem("Enregistrer", "PCD par balayage (repere capteur) + trajectoire TUM + carte PLY. Dossier : " + captureDir);
            itSnap = new NativeItem("Capture instantanee (PLY)", "Le nuage visible, en repere monde.");
            liTls = new NativeListItem<string>("Scanner terrestre : resolution", TlsNames); liTls.SelectedIndex = Math.Max(0, Array.IndexOf(TlsValues, tlsRes));
            itTls = new NativeItem("Scanner terrestre : lancer une station", "A pied. Trepied pose devant toi, dome 360 x 145 deg, export PLY a la fin.");
            itClear = new NativeItem("Effacer le nuage");
            foreach (NativeItem it in new NativeItem[] { liSensor, liView, liColor, liMode, liDecay, cbDeskew, liSize, cbPanel, cbWeather, cbSun, cbEdges, cbBloom, cbEgo, cbFoliage, liBudget, itRecord, itSnap, liTls, itTls, itClear })
                menu.Add(it);
            pool.Add(menu);
            liSensor.ItemChanged += (s, e) => { sensorId = Profiles.All[liSensor.SelectedIndex].Id; if (enabled) { tlsActive = false; SetupSensor(Profiles.ById(sensorId)); } };
            liView.ItemChanged += (s, e) => { viewMode = liView.SelectedIndex; };
            liColor.ItemChanged += (s, e) => { colorMode = liColor.SelectedIndex; };
            liMode.ItemChanged += (s, e) => { returnMode = (ReturnMode)liMode.SelectedIndex; };
            liDecay.ItemChanged += (s, e) => { decay = DecayValues[liDecay.SelectedIndex]; };
            liSize.ItemChanged += (s, e) => { pointPx = float.Parse(SizeNames[liSize.SelectedIndex], CultureInfo.InvariantCulture); };
            liBudget.ItemChanged += (s, e) => { budgetMs = BudgetValues[liBudget.SelectedIndex]; fixedBudget = 0; };
            liTls.ItemChanged += (s, e) => { tlsRes = TlsValues[liTls.SelectedIndex]; };
            cbDeskew.CheckboxChanged += (s, e) => { deskew = cbDeskew.Checked; };
            cbPanel.CheckboxChanged += (s, e) => { panelOn = cbPanel.Checked; };
            cbWeather.CheckboxChanged += (s, e) => { weatherOn = cbWeather.Checked; if (phys != null) { phys.WeatherEffects = weatherOn; phys.SetWeather(weather); } };
            cbSun.CheckboxChanged += (s, e) => { sunOn = cbSun.Checked; if (phys != null) phys.SunEffects = sunOn; };
            cbEdges.CheckboxChanged += (s, e) => { edgesOn = cbEdges.Checked; if (phys != null) phys.EdgeEffects = edgesOn; };
            cbBloom.CheckboxChanged += (s, e) => { bloomOn = cbBloom.Checked; if (phys != null) phys.Blooming = bloomOn; };
            cbEgo.CheckboxChanged += (s, e) => { showEgo = cbEgo.Checked; };
            cbFoliage.CheckboxChanged += (s, e) => { probeFlags = cbFoliage.Checked ? (probeFlags | 256) : (probeFlags & ~256); };
            itRecord.Activated += (s, e) => ToggleRecord();
            itSnap.Activated += (s, e) => Snapshot();
            itTls.Activated += (s, e) => StartTls();
            itClear.Activated += (s, e) => { if (core != null) core.Clear(); mirrorTotal = 0; };
        }

        private static int NearestDecay(float d)
        {
            int best = 0;
            for (int i = 1; i < DecayValues.Length; i++) if (Math.Abs(Math.Log(DecayValues[i] / d)) < Math.Abs(Math.Log(DecayValues[best] / d))) best = i;
            return best;
        }

        // ---------------------------------------------------------------- touches
        private void OnKeyDown(object sender, KeyEventArgs e)
        {
            try
            {
                if (e.KeyData == keyToggle) Toggle();
                else if (e.KeyData == keyMenu) menu.Visible = !menu.Visible;
                else if (e.KeyData == keySnap) Snapshot();
            }
            catch (Exception ex) { Log("Touche : " + ex); }
        }

        private void Toggle()
        {
            if (failed) { Notify("~r~LiDAR V indisponible~s~ (voir scripts\\LidarV.log)"); return; }
            if (!enabled)
            {
                if (!InitEngine()) { failed = true; Notify("~r~LiDAR V : coeur natif introuvable~s~"); return; }
                enabled = true; scanning = true;
                SetupSensor(Profiles.ById(sensorId));
                core.Clear(); mirrorTotal = 0;
                core.RenderEnable(1);
                Notify("~b~LiDAR V~s~ actif : " + profile.Name + (gpuOk ? "" : " ~o~(rendu GPU indisponible)~s~"));
            }
            else
            {
                enabled = false; scanning = false; tlsActive = false;
                DeletePuck(); mountVeh = null; DeleteTripod();
                if (rec != null) ToggleRecord();
                core.RenderEnable(0);
                Notify("~b~LiDAR V~s~ arrete");
            }
        }

        // ---------------------------------------------------------------- boucle
        private void OnTick(object sender, EventArgs e)
        {
            try
            {
                if (startActive) { startActive = false; if (!enabled) Toggle(); }
                pool.Process();
                string sd = snapDone; if (sd != null) { snapDone = null; Notify(sd); }
                AutoTestTick(Game.LastFrameTime);
                AutoTlsTick();
                if (core == null) return;
                if (!enabled) return;
                float dt = Game.LastFrameTime;
                if (dt <= 0f || dt > 0.25f || Game.IsPaused) { UpdateView(); return; }
                simT += dt;
                if (!UpdateMount(dt)) return;
                ScanFrame(dt);
                if (tlsActive && pattern.DomeIndex >= pattern.DomeTotal) FinishTls();
                if (enabled) { UpdateView(); PanelCompose(); Hud(dt); }
                PeriodicLog(dt);
            }
            catch (Exception ex)
            {
                Log("Erreur : " + ex);
                if (!failed) { failed = true; enabled = false; Notify("~r~LiDAR V : erreur~s~ (scripts\\LidarV.log)"); try { if (core != null) core.RenderEnable(0); } catch { } }
            }
        }

        private void OnAborted(object sender, EventArgs e)
        {
            try { if (rec != null) { rec.Dispose(); rec = null; } } catch { }
            try { if (core != null) core.Shutdown(); } catch { }
            DeletePuck(); DeleteTripod();
        }

        // ---------------------------------------------------------------- vue (camera du jeu -> GPU)
        private void UpdateView()
        {
            if (core == null) return;
            Vector3 cp = Function.Call<Vector3>(Hash.GET_FINAL_RENDERED_CAM_COORD);
            Vector3 cr = Function.Call<Vector3>(Hash.GET_FINAL_RENDERED_CAM_ROT, 2);
            float fov = Function.Call<float>(Hash.GET_FINAL_RENDERED_CAM_FOV);
            double p = cr.X * Math.PI / 180, roll = cr.Y * Math.PI / 180, y = cr.Z * Math.PI / 180;
            V3 f = new V3((float)(-Math.Sin(y) * Math.Cos(p)), (float)(Math.Cos(y) * Math.Cos(p)), (float)Math.Sin(p));
            V3 r0 = new V3((float)Math.Cos(y), (float)Math.Sin(y), 0f);
            V3 u0 = V3.Cross(r0, f);
            V3 r = r0 * (float)Math.Cos(roll) + u0 * (float)Math.Sin(roll);
            V3 u = V3.Cross(r, f);
            NView v = new NView();
            v.CamX = cp.X; v.CamY = cp.Y; v.CamZ = cp.Z; v.Now = (float)simT;
            v.FX = f.X; v.FY = f.Y; v.FZ = f.Z; v.Decay = decay;
            v.RX = r.X; v.RY = r.Y; v.RZ = r.Z; v.PointPx = pointPx;
            v.UX = u.X; v.UY = u.Y; v.UZ = u.Z; v.TanHalfY = (float)Math.Tan(Math.Max(5f, fov) * Math.PI / 360);
            v.Aspect = 0f; v.NearZ = 0.15f; v.FarZ = 3000f; v.ColorMode = (uint)colorMode;
            v.SensorZ = pose.O.Z; v.RangeMax = Math.Min(profile == null ? 100f : profile.MaxRange, 120f);
            v.ZLo = -2.5f; v.ZHi = 12f;
            bool menuOpen = menu.Visible;
            v.AlphaBase = menuOpen ? alphaBase * 0.5f : alphaBase;
            v.Dim = viewMode == 1 ? (menuOpen ? Math.Min(dimSensor, 0.3f) : dimSensor) : 0f;
            v.VelMax = 15f; v.IntensityGain = 1f;
            bool hudVisible = hudOn && enabled && !menuOpen && hudTex != null && hudTex.Ready;
            v.Flags = (roundPts ? 1u : 0u) | (panelOn && enabled && panelW > 0 ? 2u : 0u) | (hudVisible ? 4u : 0u);
            v.PanelX0 = panelRect[0]; v.PanelY0 = panelRect[1]; v.PanelX1 = panelRect[2]; v.PanelY1 = panelRect[3];
            v.SensorX = pose.O.X; v.SensorY = pose.O.Y; v.SensorZ2 = pose.O.Z;
            if (menuOpen) { v.HudX0 = 0f; v.HudY0 = 0f; v.HudX1 = 0.3f; v.HudY1 = 0.92f; }
            else if (hudVisible)
            {
                NStats gs; core.Stats(out gs);
                float sw = gs.Width > 0 ? gs.Width : 1920f, sh = gs.Height > 0 ? gs.Height : 1080f;
                v.HudX0 = hudX / 1280f; v.HudY0 = hudY / 720f;
                v.HudX1 = v.HudX0 + hudTex.Width / sw; v.HudY1 = v.HudY0 + hudTex.Height / sh;   // 1 texel = 1 pixel ecran
            }
            else { v.HudX0 = v.HudY0 = v.HudX1 = v.HudY1 = -1f; }
            core.RenderEnable(enabled && viewMode != 2 ? 1 : 0);
            core.View(ref v, viewLatency);
        }

        // ---------------------------------------------------------------- image de distance (canal x azimut)
        private int panelW, panelH; private byte[] panelVal; private float[] panelT; private uint[] panelRgba;
        private readonly float[] panelRect = new float[4];
        private static uint[] turboLut;

        private void SetupPanel()
        {
            switch (profile.Pattern)
            {
                case PatternKind.Spinning: panelW = 1024; panelH = profile.Channels; Rect(0.62f, profile.Channels >= 64 ? 0.24f : 0.13f); break;
                case PatternKind.Raster: panelW = 384; panelH = profile.RasterRows; Rect(0.45f, 0.22f); break;
                case PatternKind.Rosette: panelW = 128; panelH = 128; Rect(0.16f, 0.29f); break;
                default: panelW = 720; panelH = 290; Rect(0.55f, 0.42f); break;
            }
            panelVal = new byte[panelW * panelH]; panelT = new float[panelW * panelH]; panelRgba = new uint[panelW * panelH];
            for (int i = 0; i < panelT.Length; i++) panelT[i] = -1e9f;
            if (turboLut == null)
            {
                turboLut = new uint[256];
                for (int i = 0; i < 256; i++)
                {
                    double x = i / 255.0;
                    double r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))));
                    double g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))));
                    double b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))));
                    turboLut[i] = 0xFF000000u | ((uint)(Math.Max(0, Math.Min(1, b)) * 255) << 16) | ((uint)(Math.Max(0, Math.Min(1, g)) * 255) << 8) | (uint)(Math.Max(0, Math.Min(1, r)) * 255);
                }
            }
        }

        private void Rect(float halfW, float h) { panelRect[0] = -halfW; panelRect[1] = -0.975f; panelRect[2] = halfW; panelRect[3] = -0.975f + h; }

        private void PanelWrite(Job j, LidarPoint p)
        {
            if (panelVal == null || p.Ret != 0 || p.Kind == Kind.Bloom) return;
            double u, v;
            switch (profile.Pattern)
            {
                case PatternKind.Spinning:
                    { double a = j.Az % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; u = a / (2 * Math.PI); v = 1.0 - (j.Ring + 0.5) / panelH; break; }
                case PatternKind.Raster: u = j.Az / (profile.RasterH * Math.PI / 180) + 0.5; v = (j.Channel + 0.5) / panelH; break;
                case PatternKind.Rosette: { double fov = profile.RosetteFov * Math.PI / 180; u = j.Az / fov + 0.5; v = 0.5 - j.El / fov; break; }
                default: { double a = j.Az % (2 * Math.PI); u = a / (2 * Math.PI); v = (profile.DomeElevMax * Math.PI / 180 - j.El) / ((profile.DomeElevMax - profile.DomeElevMin) * Math.PI / 180); break; }
            }
            int x = (int)(u * panelW), y = (int)(v * panelH);
            if (x < 0 || y < 0 || x >= panelW || y >= panelH) return;
            int k = y * panelW + x;
            byte val = colorMode == 2 ? (byte)Math.Min(255f, p.Range / Math.Min(profile.MaxRange, 120f) * 255f) : (byte)Math.Min(255.0, p.Intensity <= 100 ? 204.0 * Math.Sqrt(p.Intensity / 100.0) : 205.0 + (p.Intensity - 100) / 3.0);
            panelVal[k] = val; panelT[k] = (float)simT;
        }

        private unsafe void PanelCompose()
        {
            if (!panelOn || panelVal == null || frameNo % 3 != 0) return;
            float stale = profile.Pattern == PatternKind.Dome ? 1e9f : Math.Max(1.5f, Math.Min(decay, 8f));
            float now = (float)simT;
            for (int i = 0; i < panelVal.Length; i++) panelRgba[i] = now - panelT[i] <= stale ? turboLut[panelVal[i]] : 0xFF0A0604u;
            fixed (uint* px = panelRgba) core.Panel(0, px, panelW, panelH);
        }

        // ---------------------------------------------------------------- HUD
        private void Hud(float dt)
        {
            statT += dt;
            if (statT < 0.5f) return;
            ptsPerSec = secPoints / statT; egoPerSec = secEgo / statT;
            long shots = stats.Shots - lastShots, dropped = stats.Dropped - lastDropped;
            shotsPerSec = shots / statT; dropPct = shots > 0 ? 100f * dropped / shots : 0f;
            readyPct = secCast > 0 ? 100f * secReady / Math.Max(1, secCast) : 0f;
            lastShots = stats.Shots; lastDropped = stats.Dropped;
            secPoints = secEgo = 0; secReady = secLost = secCast = 0;
            statT = 0f;
            hudText = BuildHud();
            if (!hudOn) return;
            if (hudTex == null) hudTex = new HudTexture();
            uint[] px = hudTex.Render(hudText);
            unsafe { fixed (uint* p = px) core.Panel(1, p, hudTex.Width, hudTex.Height); }
        }

        /// <summary>Une ligne par element ; premier caractere = couleur : '#' titre, '>' attenue, '!' alerte, ' ' normal.</summary>
        private string BuildHud()
        {
            if (profile == null) return "";
            StringBuilder b = new StringBuilder();
            string mount = tlsActive ? "trepied" : (mountVeh != null ? "toit du vehicule" : (profile.Pattern == PatternKind.Spinning ? "sac a dos" : "a la main"));
            b.Append("#LiDAR V  ").Append(profile.Name).Append("  [").Append(mount).Append("]\n");
            if (profile.Pattern == PatternKind.Dome)
                b.Append(string.Format(Fr, " station {0:0.0} %   {1:N0} / {2:N0} tirs   duree instrument {3:0.000} s\n", 100.0 * pattern.DomeIndex / Math.Max(1, pattern.DomeTotal), pattern.DomeIndex, pattern.DomeTotal, pattern.DomeTotal / profile.PointsPerSecond));
            else
                b.Append(string.Format(Fr, " {0}   {1}   compensation de mouvement : {2}\n", profile.Pattern == PatternKind.Spinning ? profile.RotHz.ToString("0", Fr) + " Hz" : "10 Hz", ModeNames[(int)returnMode], deskew ? "IMU" : "AUCUNE"));
            b.Append(string.Format(Fr, " tirs {0,9:N0}/s   points {1,9:N0}/s   capteur reel {2:N0}/s\n", shotsPerSec, ptsPerSec, profile.PointsPerSecond));
            b.Append(string.Format(Fr, " sans retour {0,4:0} %   pixels mixtes {1:0.0} %   satures {2:0.00} %\n", dropPct, 100.0 * stats.Mixed / Math.Max(1, stats.Shots), 100.0 * stats.Saturated / Math.Max(1, stats.Points)));
            b.Append(string.Format(Fr, " portee 90 %  cible 10 % : {0:0} m (fiche {1:0} m)   80 % : {2:0} m\n", phys.RangeNow(0.1f), profile.R10, phys.RangeNow(0.8f)));
            Weather w = phys.WeatherNow;
            b.Append(string.Format(Fr, ">{0}  visibilite {1:0.##} km  pluie {2:0.#} mm/h  neige {3:0.#}  sol mouille {4:0} %\n", weatherName, w.VisibilityKm, w.RainMmH, w.SnowMmH, w.Wetness * 100));
            b.Append(string.Format(Fr, ">extinction {0:0.00} /km   soleil {1:0} klx (hauteur {2:0} deg)   ciel {3:0} klx{4}\n",
                phys.AlphaNow * 1000, w.SunKlx, Math.Asin(Math.Max(-1f, Math.Min(1f, w.SunDir.Z))) * 180 / Math.PI, w.SkyKlx, w.Covered ? "   abrite" : ""));
            b.Append(string.Format(Fr, ">echos meteo : pluie {0:N0}  brouillard {1:N0}  neige {2:N0}  projections {3:N0}  soleil {4:N0}\n",
                stats.ByKind[Kind.Rain], stats.ByKind[Kind.Fog], stats.ByKind[Kind.Snow], stats.ByKind[Kind.Spray] + stats.ByKind[Kind.Dust], stats.ByKind[Kind.Sun] + stats.ByKind[Kind.Noise]));
            NStats gs; core.Stats(out gs);
            b.Append(string.Format(Fr, ">budget {0:N0} tirs/image  {1:0.0} ms  ({2:0.0} us/tir)  GPU {3:0.00} ms  {4:N0} pts affiches  {5:0} IPS",
                budget, tickMs, usPerShot, gs.CpuMs, gs.Live, Game.FPS));
            if (!gpuOk || gs.State < 0) b.Append("\n!rendu GPU indisponible : ").Append(core.LastError());
            if (rec != null) b.Append(string.Format(Fr, "\n!ENREGISTREMENT {0:mm\\:ss}   {1:N0} balayages   {2:N0} points", DateTime.Now - rec.Started, rec.Frames, rec.Points));
            return b.ToString();
        }

        // ---------------------------------------------------------------- captures
        private string CaptureRoot() { string d = Path.GetFullPath(captureDir); Directory.CreateDirectory(d); return d; }

        private void ToggleRecord()
        {
            if (!enabled) { Notify("Active d'abord le LiDAR (" + keyToggle + ")"); return; }
            if (rec == null)
            {
                string meta = "capteur=" + profile.Name + "\nnote=" + profile.Note + "\nmode_retour=" + returnMode + "\ncompensation_mouvement=" + deskew +
                              "\nrepere_capteur=x droite, y avant, z haut (metres)\nrepere_monde=GTA V (x est, y nord, z haut), carte PLY recentree sur l'origine indiquee dans l'en-tete\n" +
                              "champs_pcd=x y z intensity(0-100 diffus, 101-255 retro) ring time(s depuis debut balayage) return kind\n";
                rec = new Recorder(CaptureRoot(), profile, pose, meta);
                itRecord.Title = "Arreter l'enregistrement";
                Notify("~r~Enregistrement~s~ : " + rec.Dir);
                Log("Enregistrement : " + rec.Dir);
            }
            else
            {
                Recorder r = rec; rec = null;
                r.Dispose();
                itRecord.Title = "Enregistrer";
                Notify(string.Format(Fr, "Enregistrement termine : {0:N0} balayages, {1:N0} points", r.Frames, r.Points));
                Log("Enregistrement termine : " + r.Frames + " balayages, " + r.Points + " points");
            }
        }

        private volatile string snapDone;

        /// <summary>Capture du nuage visible : copie de l'anneau (rapide) puis ecriture PLY sur un fil d'arriere-plan.</summary>
        private void Snapshot()
        {
            if (core == null || mirror == null || mirrorTotal == 0) { Notify("Rien a capturer"); return; }
            string path = Path.Combine(CaptureRoot(), "capture_" + DateTime.Now.ToString("yyyyMMdd_HHmmss") + "_" + profile.Id + ".ply");
            NPoint[] copy = (NPoint[])mirror.Clone();
            long total = mirrorTotal; V3 origin = pose.O; string name = profile.Name;
            float minT = decay > 1e6f ? float.MinValue : (float)(simT - decay);
            System.Threading.ThreadPool.QueueUserWorkItem(_ =>
            {
                try
                {
                    int n = CloudWriter.WritePly(path, copy, total, copy.Length, origin, name, minT);
                    snapDone = string.Format(Fr, "Capture : {0:N0} points~n~~c~{1}~s~", n, path);
                    Log("Capture " + n + " points : " + path);
                }
                catch (Exception e) { snapDone = "~r~Capture impossible~s~ : " + e.Message; Log("Capture : " + e); }
            });
        }

        // ---------------------------------------------------------------- scanner terrestre
        private void StartTls()
        {
            if (!enabled) Toggle();
            if (!enabled) return;
            Ped me = Game.Player.Character;
            if (me.IsInVehicle()) { Notify("Descends du vehicule pour poser le trepied"); return; }
            DeleteTripod();
            V3 f = V(me.ForwardVector); f = new V3(f.X, f.Y, 0f).Normalized();
            Vector3 at = me.Position + G(f) * 1.3f;
            float gz = at.Z - 1f;
            using (OutputArgument o = new OutputArgument())
                if (Function.Call<bool>(Hash.GET_GROUND_Z_FOR_3D_COORD, at.X, at.Y, at.Z + 1f, o, false, false)) gz = o.GetResult<float>();
            Model m = new Model("prop_base_tripod_lampa");
            float top = 1.55f;
            if (m.IsInCdImage && m.Request(1500))
            {
                tripod = Prop.Create(m, new Vector3(at.X, at.Y, gz), false, false);
                if (tripod != null) { tripod.IsCollisionEnabled = false; tripod.Heading = me.Heading; Vector3 mn, mx; m.GetDimensions(out mn, out mx); top = Math.Max(0.8f, mx.Z - mn.Z) + 0.05f; }
                m.MarkAsNoLongerNeeded();
            }
            Pose p; p.O = new V3(at.X, at.Y, gz + top); p.F = f; p.R = V3.Cross(f, new V3(0, 0, 1)).Normalized(); p.U = new V3(0, 0, 1);
            tlsPose = p;
            if (profileBeforeTls == null) profileBeforeTls = sensorId;
            tlsActive = true;
            SetupSensor(Profiles.Tls());
            core.Clear(); mirrorTotal = 0;
            decay = 1e9f; liDecay.SelectedIndex = DecayValues.Length - 1;
            Notify(string.Format(Fr, "~b~Station terrestre~s~ : {0:N0} x {1:N0} = {2:N0} tirs ({3:0.##} deg)", pattern.DomeCols, pattern.DomeRows, pattern.DomeTotal, tlsRes));
        }

        private void FinishTls()
        {
            tlsActive = false; tlsDoneOnce = true;
            Snapshot();
            Notify(string.Format(Fr, "~g~Station terminee~s~ : duree instrument {0:0.0} s. Le nuage reste affiche (remanence infinie).", pattern.DomeTotal / profile.PointsPerSecond));
            scanning = false;
            if (profileBeforeTls != null) { sensorId = profileBeforeTls; profileBeforeTls = null; }
        }

        private void DeleteTripod() { if (tripod != null) { try { if (tripod.Exists()) tripod.Delete(); } catch { } tripod = null; } }

        // ---------------------------------------------------------------- journal
        private void PeriodicLog(float dt)
        {
            logT += dt;
            if (logT < 15f || profile == null) return;
            logT = 0f;
            Log(StatsLine());
            matSeen.Clear();
        }

        private string StatsLine()
        {
            if (profile == null || core == null) return "inactif";
            StringBuilder b = new StringBuilder();
            b.Append(string.Format(CultureInfo.InvariantCulture, "STATS {0} budget={1} tick={2:0.00}ms natif={3:0.00}ms eau={22:0.00}ms tirs/s={4:0} pts/s={5:0} sans_retour={6:0.0}% sondes_ok={7:0}% us/tir={8:0.0} vols={9} meteo={10} vis={11:0.##} pluie={12:0.0} neige={13:0.0} mouille={14:0.00} soleil={15:0}klx abrite={16} portee10={17:0} IPS={18:0} vue={19} couleurs={20} remanence={21}",
                profile.Id, budget, tickMs, taskMs, shotsPerSec, ptsPerSec, dropPct, readyPct, usPerShot, nVols, weatherName, weather.VisibilityKm, weather.RainMmH, weather.SnowMmH, weather.Wetness, weather.SunKlx, weather.Covered, phys.RangeNow(0.1f), Game.FPS, viewMode, colorMode, decay, waterMs));
            NStats gs; core.Stats(out gs);
            b.Append(string.Format(CultureInfo.InvariantCulture, " GPU etat={0} images={1} {2}x{3} cpu={4:0.00}ms affiches={5}", gs.State, gs.Frames, gs.Width, gs.Height, gs.CpuMs, gs.Live));
            List<KeyValuePair<uint, int>> top = new List<KeyValuePair<uint, int>>(matSeen);
            top.Sort((a, c) => c.Value.CompareTo(a.Value));
            b.Append(" materiaux:");
            for (int i = 0; i < Math.Min(8, top.Count); i++) { string n; matName.TryGetValue(top[i].Key, out n); b.Append(' ').Append(n).Append('=').Append(top[i].Value); }
            if (unknownMat.Count > 0) { b.Append(" inconnus:"); foreach (KeyValuePair<uint, int> kv in unknownMat) b.Append(' ').Append(kv.Key.ToString("X8")).Append('=').Append(kv.Value); }
            b.Append(" echos:");
            for (int i = 0; i < 16; i++) if (stats.ByKind[i] > 0) b.Append(' ').Append(Kind.Names[i].Replace(' ', '_')).Append('=').Append(stats.ByKind[i]);
            return b.ToString();
        }

        private static void Notify(string msg) { Notification.PostTicker(msg, false, false); }

        private static void Log(string msg)
        {
            try { File.AppendAllText(LogPath, DateTime.Now.ToString("HH:mm:ss") + " " + msg + Environment.NewLine); } catch { }
        }
    }
}

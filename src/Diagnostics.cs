// LiDAR V : diagnostic report for testers (Ctrl+Alt+O > Diagnostic report, or written automatically on errors).
// Everything a bug report needs in one file: versions of the game and of every hook, graphics path, GPU, render and probe
// statistics, settings, and the tail of LidarV.log. User names and profile paths are scrubbed before writing.
using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using GTA;
using Microsoft.Win32;

namespace LidarV
{
    public sealed partial class LidarScript
    {
        public const string ModVersion = "1.2.0-enhanced-exp.1";
        private float diagSinceEnable;
        private bool diagWatchdogDone, diagAutoDone, diagNoticeDone;

        // Called every tick: if the sensor is on but the GPU hook has drawn nothing for 10 s, save a report once.
        private void DiagTick(float dt)
        {
            if (!enabled || core == null) { diagSinceEnable = 0f; return; }
            diagSinceEnable += dt;
            if (diagWatchdogDone || diagSinceEnable < 10f) return;
            diagWatchdogDone = true;
            NStats gs; core.Stats(out gs);
            if (gs.Frames > 0) return;
            string p = WriteReport("watchdog: sensor on for 10 s but the present callback drew no frame");
            Notify("~o~LiDAR V: nothing drawn yet~s~. Diagnostic report saved: ~c~" + Path.GetFileName(p) + "~s~ (please attach it to a GitHub issue)");
        }

        private void DiagAuto(string reason)
        {
            if (diagAutoDone) return;
            diagAutoDone = true;
            try { string p = WriteReport(reason); Notify("Diagnostic report saved: ~c~" + Path.GetFileName(p) + "~s~"); } catch { }
        }

        private void DiagNotice()
        {
            if (diagNoticeDone) return;
            diagNoticeDone = true;
            Notify("~o~Experimental build " + ModVersion + "~s~: please report results (Ctrl+Alt+O > Diagnostic report).");
        }

        private string WriteReport(string reason)
        {
            string dir = Path.Combine("scripts", "LidarV");
            Directory.CreateDirectory(dir);
            string path = Path.Combine(dir, "diagnostic_" + DateTime.Now.ToString("yyyyMMdd_HHmmss") + ".txt");
            File.WriteAllText(path, Scrub(BuildReport(reason)), new UTF8Encoding(false));
            Log("Diagnostic report: " + path);
            return path;
        }

        private string BuildReport(string reason)
        {
            StringBuilder b = new StringBuilder();
            Action<string, object> kv = (k, v) => b.Append(k.PadRight(22)).Append(": ").Append(v).Append("\r\n");
            Func<Func<object>, object> safe = f => { try { return f(); } catch (Exception e) { return "? (" + e.GetType().Name + ")"; } };
            b.Append("LiDAR V diagnostic report - attach this file to https://github.com/martzloffeyden-hub/GTA-LIDAR/issues\r\n\r\n");
            kv("Reason", reason);
            kv("Time", DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"));
            b.Append("\r\n[Versions]\r\n");
            kv("LiDAR V", ModVersion);
            kv("Native core", safe(() => core != null ? (object)core.Version() : "not loaded"));
            kv("Game", safe(() => { ProcessModule m = Process.GetCurrentProcess().MainModule; return m.ModuleName + " " + m.FileVersionInfo.FileVersion + (m.ModuleName.IndexOf("Enhanced", StringComparison.OrdinalIgnoreCase) >= 0 ? "  (Enhanced)" : "  (Legacy)"); }));
            kv("ScriptHookV", safe(() => ModuleVersion("ScriptHookV.dll")));
            kv("SHVDN core (.asi)", safe(() => typeof(SHVDN.ScriptDomain).Assembly.GetName().Version + "  " + Path.GetFileName(typeof(SHVDN.ScriptDomain).Assembly.Location)));
            kv("SHVDN API v3", safe(() => typeof(Script).Assembly.GetName().Version));
            kv("SHVDN TLS task API", shvdnOk ? "present" : "MISSING (needs v3.7.0 nightly or SHVDN Enhanced)");
            kv("LemonUI", safe(() => typeof(LemonUI.ObjectPool).Assembly.GetName().Version));
            kv("Windows", safe(() => WindowsVersion()));
            kv(".NET CLR", Environment.Version);
            b.Append("\r\n[Graphics]\r\n");
            if (core != null)
            {
                int api = core.RenderApi != null ? core.RenderApi() : -1;
                kv("Present path", api == 11 ? "Direct3D 11 (Legacy)" : api == 12 ? "Direct3D 12 via D3D11On12 (Enhanced)" : api == 0 ? "not initialised yet" : "unknown (old native core)");
                kv("D3D12 direct queues", safe(() => core.D3d12Queues != null ? (object)core.D3d12Queues() : "n/a"));
                kv("GPU", safe(() => core.GpuName != null ? PtrStr(core.GpuName()) : "n/a"));
                NStats gs; core.Stats(out gs);
                kv("Render state", gs.State + " (1 ok, 0 waiting, -1 failed)");
                kv("Frames drawn", gs.Frames);
                kv("Back buffer", gs.Width + " x " + gs.Height);
                kv("Points on GPU", gs.Live + " / " + gs.Capacity);
                kv("Render CPU time", gs.CpuMs.ToString("0.000") + " ms");
                kv("Render errors", gs.Errors);
                kv("Native last error", safe(() => core.LastError()));
            }
            else kv("Native core", "not loaded (sensor never turned on, or load failed)");
            b.Append("\r\n[Sensor]\r\n");
            kv("Enabled / failed", enabled + " / " + failed);
            kv("Sensor", profile != null ? profile.Name : sensorId);
            kv("Return mode", returnMode);
            kv("View / colours", viewMode + " / " + colorMode);
            kv("Persistence", decay + " s");
            kv("Budget", budgetMs + " ms, " + budget + " rays/frame, " + usPerShot.ToString("0.0") + " us/ray");
            kv("Probe flags", probeFlags);
            kv("Shots / points", shotsPerSec.ToString("0") + " /s, " + ptsPerSec.ToString("0") + " /s");
            kv("Weather", weatherName);
            kv("FPS", safe(() => Game.FPS.ToString("0")));
            b.Append("\r\n[LidarV.log - last 80 lines]\r\n");
            b.Append(safe(() => Tail(LogPath, 80)));
            return b.ToString();
        }

        private static string PtrStr(IntPtr p) { return p == IntPtr.Zero ? "" : System.Runtime.InteropServices.Marshal.PtrToStringAnsi(p); }

        private static string ModuleVersion(string name)
        {
            foreach (ProcessModule m in Process.GetCurrentProcess().Modules)
                if (string.Equals(m.ModuleName, name, StringComparison.OrdinalIgnoreCase)) return m.FileVersionInfo.FileVersion;
            return "not loaded";
        }

        private static string WindowsVersion()
        {
            using (RegistryKey k = Registry.LocalMachine.OpenSubKey(@"SOFTWARE\Microsoft\Windows NT\CurrentVersion"))
                return k == null ? Environment.OSVersion.VersionString : k.GetValue("ProductName") + " " + k.GetValue("DisplayVersion") + " build " + k.GetValue("CurrentBuild") + "." + k.GetValue("UBR");
        }

        private static string Tail(string path, int lines)
        {
            if (!File.Exists(path)) return "(no log)\r\n";
            string[] all;
            using (FileStream f = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
            using (StreamReader r = new StreamReader(f)) all = r.ReadToEnd().Split('\n');
            StringBuilder b = new StringBuilder();
            for (int i = Math.Max(0, all.Length - lines); i < all.Length; i++) b.Append(all[i].TrimEnd('\r')).Append("\r\n");
            return b.ToString();
        }

        // privacy: reports are meant to be posted publicly
        private static string Scrub(string s)
        {
            string profileDir = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), user = Environment.UserName;
            if (!string.IsNullOrEmpty(profileDir)) s = s.Replace(profileDir, "%USERPROFILE%");
            if (!string.IsNullOrEmpty(user) && user.Length >= 3) s = s.Replace(user, "<user>");
            return s;
        }
    }
}

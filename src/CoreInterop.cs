// LiDAR V : pont vers LidarCore.dll (structures alignees octet pour octet sur native\LidarCore.cpp).
// La DLL est chargee par chemin (copie horodatee par contenu) : un SHVDN Reload ne verrouille jamais le fichier installe.
using System;
using System.Runtime.InteropServices;

namespace LidarV
{
    [StructLayout(LayoutKind.Sequential, Pack = 4)] public struct NRay { public float Ox, Oy, Oz, Ex, Ey, Ez; }
    [StructLayout(LayoutKind.Sequential, Pack = 4)] public struct NHit { public int Status, Hit; public float X, Y, Z, Nx, Ny, Nz; public uint Mat; public int Ent; }
    [StructLayout(LayoutKind.Sequential, Pack = 4)] public struct NPoint { public float X, Y, Z, T; public uint A, B; }
    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    public struct NView
    {
        public float CamX, CamY, CamZ, Now;
        public float FX, FY, FZ, Decay;
        public float RX, RY, RZ, PointPx;
        public float UX, UY, UZ, TanHalfY;
        public float Aspect, NearZ, FarZ; public uint ColorMode;
        public float InvW, InvH, SensorZ, RangeMax;
        public float ZLo, ZHi, AlphaBase; public uint Flags;
        public uint BaseIndex, Capacity; public float Dim, VelMax;
        public float PanelX0, PanelY0, PanelX1, PanelY1;
        public float SensorX, SensorY, SensorZ2, IntensityGain;
        public float HudX0, HudY0, HudX1, HudY1;   // zone laissee au HUD/menu (0..1)
    }
    [StructLayout(LayoutKind.Sequential, Pack = 4)] public struct NStats { public int State, Frames, Width, Height, Live, Capacity; public float CpuMs; public int Errors; }

    public unsafe sealed class Core
    {
        [DllImport("kernel32.dll", EntryPoint = "LoadLibraryW", CharSet = CharSet.Unicode, SetLastError = true)] private static extern IntPtr LoadLibrary(string path);
        [DllImport("kernel32.dll", CharSet = CharSet.Ansi, ExactSpelling = true)] private static extern IntPtr GetProcAddress(IntPtr module, string name);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DVersion();
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DInit([MarshalAs(UnmanagedType.LPStr)] string log, int capacity, int latency);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DVoid();
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DInt(int v);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DNatives(ulong start, ulong startSync, ulong resultMat, ulong water);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DCast(NRay* rays, int n, int flags, int ignore, int options, int* handles);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DCollect(int* handles, int n, NHit* outHits);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DCastSync(NRay* rays, int n, int flags, int ignore, int options, NHit* outHits);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DWater(float* xy, int n, float refZ, float* outH);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DPoints(NPoint* p, int n);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DView(ref NView v, int latency);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DPanel(int id, uint* rgba, int w, int h);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DStats(out NStats s);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate IntPtr DLastError();
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void DCapture([MarshalAs(UnmanagedType.LPStr)] string path);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int DTestRender(int w, int h, NPoint* p, int n, ref NView v, uint* outPixels, int clearArgb);

        public DVersion Version; public DInit Init; public DVoid Shutdown, Clear; public DInt RenderEnable; public DNatives SetNatives;
        public DCast Cast; public DCollect Collect; public DCastSync CastSync; public DWater Water;
        public DPoints Points; public DView View; public DPanel Panel; public DStats Stats; public DLastError LastErrorPtr; public DTestRender TestRender; public DCapture Capture;
        public DVersion RenderApi, D3d12Queues; public DLastError GpuName;   // diagnostics (native v4+), null with an older core
        public readonly IntPtr Module;

        public Core(string path)
        {
            Module = LoadLibrary(path);
            if (Module == IntPtr.Zero) throw new InvalidOperationException("LoadLibrary " + path + " : erreur " + Marshal.GetLastWin32Error());
            Version = Get<DVersion>("lc_version"); Init = Get<DInit>("lc_init"); Shutdown = Get<DVoid>("lc_shutdown"); Clear = Get<DVoid>("lc_clear");
            RenderEnable = Get<DInt>("lc_render_enable"); SetNatives = Get<DNatives>("lc_set_natives");
            Cast = Get<DCast>("lc_cast"); Collect = Get<DCollect>("lc_collect"); CastSync = Get<DCastSync>("lc_cast_sync"); Water = Get<DWater>("lc_water");
            Points = Get<DPoints>("lc_points"); View = Get<DView>("lc_view"); Panel = Get<DPanel>("lc_panel"); Stats = Get<DStats>("lc_stats");
            LastErrorPtr = Get<DLastError>("lc_last_error"); TestRender = Get<DTestRender>("lc_test_render"); Capture = Get<DCapture>("lc_capture");
            RenderApi = Optional<DVersion>("lc_render_api"); D3d12Queues = Optional<DVersion>("lc_d3d12_queues"); GpuName = Optional<DLastError>("lc_gpu_name");
        }

        private T Optional<T>(string name) where T : class
        {
            IntPtr f = GetProcAddress(Module, name);
            return f == IntPtr.Zero ? null : Marshal.GetDelegateForFunctionPointer(f, typeof(T)) as T;
        }

        private T Get<T>(string name) where T : class
        {
            IntPtr f = GetProcAddress(Module, name);
            if (f == IntPtr.Zero) throw new InvalidOperationException("Export absent : " + name);
            return Marshal.GetDelegateForFunctionPointer(f, typeof(T)) as T;
        }

        public string LastError() { IntPtr p = LastErrorPtr(); return p == IntPtr.Zero ? "" : Marshal.PtrToStringAnsi(p); }

        /// <summary>Point GPU : intensite | anneau | type d'echo | rang de retour | classe ; distance et vitesse en demi-flottants.</summary>
        public static NPoint Pack(LidarPoint p)
        {
            NPoint n;
            n.X = p.World.X; n.Y = p.World.Y; n.Z = p.World.Z; n.T = p.T;
            n.A = p.Intensity | ((uint)p.Ring << 8) | ((uint)(p.Kind & 15) << 16) | ((uint)(p.Ret & 3) << 20) | ((uint)p.Cls << 24);
            n.B = Physics.Half(p.Range) | ((uint)Physics.Half(p.Vel) << 16);
            return n;
        }
    }
}

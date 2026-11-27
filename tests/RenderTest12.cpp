// LiDAR V - offline GPU bench for the GTA V Enhanced (DirectX 12) path.
// Plays the game's role with a real D3D12 device, direct queue and flip-model swap chain, then drives the mod's present
// callback exactly as ScriptHookV does (lc_test_present). Pixels are read back from the D3D12 back buffer.
// Checks: D3D12 detection, D3D11On12 device on the game's queue, projection/colours/persistence (same scene as the D3D11
// bench), HDR/10-bit back-buffer formats, ResizeBuffers right after our frame (no reference kept on the game's buffers),
// a 300-frame soak (errors, memory), clean shutdown, no device removal, and zero D3D12 debug-layer errors when available.
// Build: g++ -std=c++17 -O2 -Wall -Wextra -static -o RenderTest12.exe tests/RenderTest12.cpp
#define WIN32_LEAN_AND_MEAN
#define WIDL_EXPLICIT_AGGREGATE_RETURNS
#include <windows.h>
#include <d3d12.h>
#include <dxgi1_4.h>
#include <psapi.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <vector>

struct GPoint { float x, y, z, t; uint32_t a, b; };
struct View {
    float camPos[3]; float now; float camF[3]; float decay; float camR[3]; float pointPx; float camU[3]; float tanHalfY;
    float aspect, nearZ, farZ; uint32_t colorMode; float invScreen[2]; float sensorZ; float rangeMax;
    float zLo, zHi, alphaBase; uint32_t flags; uint32_t baseIndex, capacity; float dim; float velMax;
    float panelRect[4]; float sensorPos[3]; float intensityGain; float hudRect[4];
};
struct RenderStats { int state; int frames; int width, height; int live; int capacity; float cpuMs; int errors; };

typedef int (*FnInit)(const char*, int, int);
typedef void (*FnPoints)(const GPoint*, int);
typedef void (*FnView)(const View*, int);
typedef void (*FnInt)(int);
typedef void (*FnVoid)();
typedef void (*FnPresent)(void*);
typedef int (*FnApi)();
typedef const char* (*FnStr)();
typedef void (*FnStats)(RenderStats*);

static int g_checks = 0, g_fails = 0;
static void Check(bool ok, const char* what, const char* detail = nullptr)
{
    g_checks++; if (!ok) g_fails++;
    printf("%s %s%s%s%s\n", ok ? "OK  " : "FAIL", what, detail ? "  [" : "", detail ? detail : "", detail ? "]" : "");
}

static uint16_t Half(float f)
{
    uint32_t x; memcpy(&x, &f, 4);
    uint32_t s = (x >> 16) & 0x8000, e = (x >> 23) & 255, m = x & 0x7FFFFF;
    if (e < 113) return (uint16_t)s;
    if (e > 142) return (uint16_t)(s | 0x7BFF);
    return (uint16_t)(s | ((e - 112) << 10) | (m >> 13));
}
static float FromHalf(uint16_t h)
{
    uint32_t s = (h & 0x8000u) << 16, e = (h >> 10) & 31, m = h & 1023, x;
    if (e == 0) x = s; else x = s | ((e + 112) << 23) | (m << 13);
    float f; memcpy(&f, &x, 4); return f;
}
static GPoint P(float x, float y, float z, float t, uint32_t kind, uint32_t inten)
{
    GPoint p = { x, y, z, t, inten | ((kind & 15) << 16), (uint32_t)Half(sqrtf(x * x + y * y + z * z)) };
    return p;
}

struct Ctx
{
    ID3D12Device* dev; ID3D12CommandQueue* q; ID3D12CommandAllocator* alloc; ID3D12GraphicsCommandList* list;
    ID3D12Fence* fence; HANDLE ev; UINT64 fv; IDXGISwapChain3* sc; DXGI_FORMAT fmt; UINT w, h;
    ID3D12Resource* upload; ID3D12Resource* readback; D3D12_PLACED_SUBRESOURCE_FOOTPRINT fp; UINT64 bytes;
};

static void WaitIdle(Ctx& c) { c.q->Signal(c.fence, ++c.fv); if (c.fence->GetCompletedValue() < c.fv) { c.fence->SetEventOnCompletion(c.fv, c.ev); WaitForSingleObject(c.ev, 5000); } }

static ID3D12Resource* Buffer(ID3D12Device* d, D3D12_HEAP_TYPE t, UINT64 size, D3D12_RESOURCE_STATES st)
{
    D3D12_HEAP_PROPERTIES hp = {}; hp.Type = t;
    D3D12_RESOURCE_DESC rd = {}; rd.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER; rd.Width = size; rd.Height = 1; rd.DepthOrArraySize = 1;
    rd.MipLevels = 1; rd.SampleDesc.Count = 1; rd.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    ID3D12Resource* r = nullptr;
    d->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE, &rd, st, nullptr, __uuidof(ID3D12Resource), (void**)&r);
    return r;
}

static void Barrier(ID3D12GraphicsCommandList* l, ID3D12Resource* r, D3D12_RESOURCE_STATES a, D3D12_RESOURCE_STATES b)
{
    D3D12_RESOURCE_BARRIER br = {}; br.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    br.Transition.pResource = r; br.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    br.Transition.StateBefore = a; br.Transition.StateAfter = b;
    l->ResourceBarrier(1, &br);
}

static UINT Bpp(DXGI_FORMAT f) { return f == DXGI_FORMAT_R16G16B16A16_FLOAT ? 8 : 4; }

// encode 0x203040 ("the game's image") in the back-buffer format
static void FillClear(uint8_t* p, DXGI_FORMAT f)
{
    float r = 0x20 / 255.f, g = 0x30 / 255.f, b = 0x40 / 255.f;
    if (f == DXGI_FORMAT_B8G8R8A8_UNORM) { p[0] = 0x40; p[1] = 0x30; p[2] = 0x20; p[3] = 255; }
    else if (f == DXGI_FORMAT_R8G8B8A8_UNORM) { p[0] = 0x20; p[1] = 0x30; p[2] = 0x40; p[3] = 255; }
    else if (f == DXGI_FORMAT_R10G10B10A2_UNORM) { uint32_t v = (uint32_t)(r * 1023 + .5f) | ((uint32_t)(g * 1023 + .5f) << 10) | ((uint32_t)(b * 1023 + .5f) << 20) | (3u << 30); memcpy(p, &v, 4); }
    else { uint16_t v[4] = { Half(r), Half(g), Half(b), Half(1.f) }; memcpy(p, v, 8); }
}
static void Decode(const uint8_t* p, DXGI_FORMAT f, int* r, int* g, int* b)
{
    if (f == DXGI_FORMAT_B8G8R8A8_UNORM) { *b = p[0]; *g = p[1]; *r = p[2]; }
    else if (f == DXGI_FORMAT_R8G8B8A8_UNORM) { *r = p[0]; *g = p[1]; *b = p[2]; }
    else if (f == DXGI_FORMAT_R10G10B10A2_UNORM) { uint32_t v; memcpy(&v, p, 4); *r = (int)((v & 1023) * 255 / 1023); *g = (int)(((v >> 10) & 1023) * 255 / 1023); *b = (int)(((v >> 20) & 1023) * 255 / 1023); }
    else { uint16_t v[4]; memcpy(v, p, 8); auto c = [](float x) { return (int)(fminf(fmaxf(x, 0.f), 1.f) * 255 + .5f); }; *r = c(FromHalf(v[0])); *g = c(FromHalf(v[1])); *b = c(FromHalf(v[2])); }
}

static void PrepareBuffers(Ctx& c)
{
    if (c.upload) { c.upload->Release(); c.upload = nullptr; }
    if (c.readback) { c.readback->Release(); c.readback = nullptr; }
    ID3D12Resource* bb = nullptr; c.sc->GetBuffer(0, __uuidof(ID3D12Resource), (void**)&bb);
    D3D12_RESOURCE_DESC d = bb->GetDesc(); bb->Release();
    c.dev->GetCopyableFootprints(&d, 0, 1, 0, &c.fp, nullptr, nullptr, &c.bytes);
    c.upload = Buffer(c.dev, D3D12_HEAP_TYPE_UPLOAD, c.bytes, D3D12_RESOURCE_STATE_GENERIC_READ);
    c.readback = Buffer(c.dev, D3D12_HEAP_TYPE_READBACK, c.bytes, D3D12_RESOURCE_STATE_COPY_DEST);
    uint8_t* m = nullptr; D3D12_RANGE none = { 0, 0 };
    c.upload->Map(0, &none, (void**)&m);
    for (UINT y = 0; y < c.h; y++) for (UINT x = 0; x < c.w; x++) FillClear(m + c.fp.Offset + (size_t)y * c.fp.Footprint.RowPitch + (size_t)x * Bpp(c.fmt), c.fmt);
    c.upload->Unmap(0, nullptr);
}

// One "game" frame: the game draws its image, then ScriptHookV calls the mod's present callback, then we read the
// back buffer as it would be presented, then Present.
static void Frame(Ctx& c, FnPresent present, std::vector<uint8_t>* pixels)
{
    ID3D12Resource* bb = nullptr;
    c.sc->GetBuffer(c.sc->GetCurrentBackBufferIndex(), __uuidof(ID3D12Resource), (void**)&bb);
    D3D12_TEXTURE_COPY_LOCATION tex = {}; tex.pResource = bb; tex.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX; tex.SubresourceIndex = 0;
    D3D12_TEXTURE_COPY_LOCATION buf = {}; buf.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT; buf.PlacedFootprint = c.fp;
    c.alloc->Reset(); c.list->Reset(c.alloc, nullptr);
    Barrier(c.list, bb, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
    buf.pResource = c.upload; c.list->CopyTextureRegion(&tex, 0, 0, 0, &buf, nullptr);
    Barrier(c.list, bb, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
    c.list->Close();
    ID3D12CommandList* ls[1] = { c.list }; c.q->ExecuteCommandLists(1, ls);
    WaitIdle(c);
    present(c.sc);                                   // the mod renders here, on the game's queue
    if (pixels)
    {
        c.alloc->Reset(); c.list->Reset(c.alloc, nullptr);
        Barrier(c.list, bb, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_SOURCE);
        buf.pResource = c.readback; c.list->CopyTextureRegion(&buf, 0, 0, 0, &tex, nullptr);
        Barrier(c.list, bb, D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_PRESENT);
        c.list->Close(); c.q->ExecuteCommandLists(1, ls);
        WaitIdle(c);
        uint8_t* m = nullptr; D3D12_RANGE all = { 0, (SIZE_T)c.bytes };
        c.readback->Map(0, &all, (void**)&m);
        pixels->assign(m, m + c.bytes);
        D3D12_RANGE none = { 0, 0 }; c.readback->Unmap(0, &none);
    }
    bb->Release();
    c.sc->Present(0, 0);
    WaitIdle(c);
}

int main(int argc, char** argv)
{
    const char* dllPath = argc > 1 ? argv[1] : "LidarCore.dll";
    HMODULE lc = LoadLibraryA(dllPath);
    if (!lc) { printf("FAIL cannot load %s\n", dllPath); return 1; }
    auto get = [&](const char* n) { FARPROC f = GetProcAddress(lc, n); if (!f) { printf("FAIL export %s missing\n", n); exit(1); } return (void*)f; };
    FnInit init = (FnInit)get("lc_init"); FnPoints points = (FnPoints)get("lc_points"); FnView view = (FnView)get("lc_view");
    FnInt renderOn = (FnInt)get("lc_render_enable"); FnVoid shutdown = (FnVoid)get("lc_shutdown"); FnPresent present = (FnPresent)get("lc_test_present");
    FnApi api = (FnApi)get("lc_render_api"); FnStr gpu = (FnStr)get("lc_gpu_name"); FnStr lastErr = (FnStr)get("lc_last_error"); FnStats stats = (FnStats)get("lc_stats");

    HMODULE d3d12 = LoadLibraryA("d3d12.dll"), dxgi = LoadLibraryA("dxgi.dll");
    typedef HRESULT (WINAPI* FnDebug)(REFIID, void**);
    typedef HRESULT (WINAPI* FnCreate)(IUnknown*, D3D_FEATURE_LEVEL, REFIID, void**);
    typedef HRESULT (WINAPI* FnFactory)(UINT, REFIID, void**);
    FnDebug getDebug = (FnDebug)(void*)GetProcAddress(d3d12, "D3D12GetDebugInterface");
    FnCreate create = (FnCreate)(void*)GetProcAddress(d3d12, "D3D12CreateDevice");
    FnFactory factory = (FnFactory)(void*)GetProcAddress(dxgi, "CreateDXGIFactory2");
    if (!create || !factory) { printf("FAIL D3D12 runtime not available\n"); return 1; }

    ID3D12Debug* dbg = nullptr;
    bool debugLayer = getDebug && SUCCEEDED(getDebug(__uuidof(ID3D12Debug), (void**)&dbg));
    if (debugLayer) dbg->EnableDebugLayer();
    printf("D3D12 debug layer: %s\n", debugLayer ? "ON (validation active)" : "not installed (Windows optional feature 'Graphics Tools')");

    Ctx c = {};
    IDXGIFactory4* fac = nullptr; factory(0, __uuidof(IDXGIFactory4), (void**)&fac);
    if (FAILED(create(nullptr, D3D_FEATURE_LEVEL_11_0, __uuidof(ID3D12Device), (void**)&c.dev)))
    {
        IDXGIAdapter* warp = nullptr; fac->EnumWarpAdapter(__uuidof(IDXGIAdapter), (void**)&warp);
        if (FAILED(create(warp, D3D_FEATURE_LEVEL_11_0, __uuidof(ID3D12Device), (void**)&c.dev))) { printf("FAIL no D3D12 device\n"); return 1; }
        warp->Release();
    }
    ID3D12InfoQueue* iq = nullptr;
    if (debugLayer) c.dev->QueryInterface(__uuidof(ID3D12InfoQueue), (void**)&iq);
    D3D12_COMMAND_QUEUE_DESC qd = {}; qd.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    c.dev->CreateCommandQueue(&qd, __uuidof(ID3D12CommandQueue), (void**)&c.q);
    c.dev->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, __uuidof(ID3D12CommandAllocator), (void**)&c.alloc);
    c.dev->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, c.alloc, nullptr, __uuidof(ID3D12GraphicsCommandList), (void**)&c.list);
    c.list->Close();
    c.dev->CreateFence(0, D3D12_FENCE_FLAG_NONE, __uuidof(ID3D12Fence), (void**)&c.fence);
    c.ev = CreateEventA(nullptr, FALSE, FALSE, nullptr);

    WNDCLASSA wc = {}; wc.lpfnWndProc = DefWindowProcA; wc.hInstance = GetModuleHandleA(nullptr); wc.lpszClassName = "LidarV12Bench";
    RegisterClassA(&wc);
    HWND hwnd = CreateWindowA("LidarV12Bench", "LiDAR V D3D12 bench", WS_OVERLAPPEDWINDOW, 0, 0, 640, 360, nullptr, nullptr, wc.hInstance, nullptr);
    c.w = 640; c.h = 360; c.fmt = DXGI_FORMAT_B8G8R8A8_UNORM;
    DXGI_SWAP_CHAIN_DESC1 sd = {}; sd.Width = c.w; sd.Height = c.h; sd.Format = c.fmt; sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 3; sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    IDXGISwapChain1* sc1 = nullptr;
    HRESULT hr = fac->CreateSwapChainForHwnd(c.q, hwnd, &sd, nullptr, nullptr, &sc1);
    if (FAILED(hr)) { printf("FAIL CreateSwapChainForHwnd 0x%08lX\n", (unsigned long)hr); return 1; }
    sc1->QueryInterface(__uuidof(IDXGISwapChain3), (void**)&c.sc); sc1->Release();

    init(nullptr, 65536, 0);   // no ScriptHookV here: returns 0 after setting capacity/latency, which is all the renderer needs
    char det[256];
    const float tanHalf = tanf(30.f * 3.14159265f / 180.f);
    View v = {}; v.now = 10.f; v.camF[1] = 1; v.decay = 1.f; v.camR[0] = 1; v.pointPx = 6.f; v.camU[2] = 1; v.tanHalfY = tanHalf;
    v.nearZ = 0.1f; v.farZ = 2000.f; v.colorMode = 4; v.rangeMax = 100; v.zLo = -2; v.zHi = 8; v.alphaBase = 1.f; v.dim = 0.5f; v.velMax = 20; v.intensityGain = 1;
    GPoint pts[4] = { P(0, 10, 0, 9.9f, 2, 50), P(2, 10, 0, 9.9f, 1, 50), P(0, -10, 0, 9.9f, 11, 50), P(-2, 10, 0, 5.f, 11, 50) };
    renderOn(1);

    auto scene = [&](std::vector<uint8_t>& px) { points(pts, 4); view(&v, 0); Frame(c, present, &px); };
    auto at = [&](const std::vector<uint8_t>& px, int x, int y, int* r, int* g, int* b) { Decode(px.data() + c.fp.Offset + (size_t)y * c.fp.Footprint.RowPitch + (size_t)x * Bpp(c.fmt), c.fmt, r, g, b); };

    PrepareBuffers(c);
    std::vector<uint8_t> px;
    FnApi queues = (FnApi)get("lc_d3d12_queues");
    scene(px);                                       // frame 1: D3D12 detected, ExecuteCommandLists hook installed
    snprintf(det, sizeof det, "queues seen %d, api %d", queues(), api());
    Check(queues() >= 0 && api() == 0, "Frame 1: D3D12 swap chain detected, queue hook installed, nothing drawn yet", det);
    scene(px);                                       // frame 2: the game's ExecuteCommandLists reveals its queue
    snprintf(det, sizeof det, "%d direct queue(s)", queues());
    Check(queues() == 1, "Game's direct queue captured by the hook (exactly one)", det);
    Check(api() == 12, "D3D11On12 device created on the game's queue", lastErr());
    snprintf(det, sizeof det, "%s", gpu()); Check(det[0] != 0, "Adapter name available for diagnostic reports", det);
    RenderStats st; stats(&st);
    snprintf(det, sizeof det, "state %d, frames %d, %dx%d, errors %d", st.state, st.frames, st.width, st.height, st.errors);
    Check(st.state == 1 && st.frames >= 1 && st.errors == 0 && st.width == 640, "Frame rendered through the present callback", det);
    int r, g, b;
    at(px, 320, 180, &r, &g, &b); snprintf(det, sizeof det, "%d,%d,%d", r, g, b);
    Check(g > 200 && r < 90, "Point at screen centre, 'foliage' colour (same scene as the D3D11 bench)", det);
    float sx = 1.f / (tanHalf * 640.f / 360.f);
    int xr = (int)lroundf((2.f * sx / 10.f + 1.f) / 2.f * 640), xl = (int)lroundf((-2.f * sx / 10.f + 1.f) / 2.f * 640);
    at(px, xr, 180, &r, &g, &b); snprintf(det, sizeof det, "pixel %d: %d,%d,%d", xr, r, g, b);
    Check(b > 200 && g > 200 && r < 60, "Exact projection (x = 2 m at 10 m), 'glass' colour", det);
    at(px, xl, 180, &r, &g, &b); snprintf(det, sizeof det, "%d,%d,%d", r, g, b);
    Check(r < 60, "Point older than the persistence: erased", det);
    at(px, 5, 5, &r, &g, &b); snprintf(det, sizeof det, "%d,%d,%d", r, g, b);
    Check(r < 0x20 && b < 0x40 && b > 0x15, "'Sensor view' veil over the game image", det);

    // ResizeBuffers right after our frame: fails with DXGI_ERROR_INVALID_CALL if any reference to a back buffer survived
    WaitIdle(c);
    hr = c.sc->ResizeBuffers(0, 800, 450, DXGI_FORMAT_UNKNOWN, 0);
    snprintf(det, sizeof det, "0x%08lX", (unsigned long)hr);
    Check(SUCCEEDED(hr), "ResizeBuffers succeeds right after a LiDAR V frame (no reference held on the game's buffers)", det);
    c.w = 800; c.h = 450; PrepareBuffers(c); scene(px);
    at(px, 400, 225, &r, &g, &b); snprintf(det, sizeof det, "%d,%d,%d", r, g, b);
    Check(g > 200 && r < 90, "Rendering follows the new size (centre of 800x450)", det);

    // back-buffer formats a D3D12 game can present with, including HDR
    DXGI_FORMAT fmts[3] = { DXGI_FORMAT_R8G8B8A8_UNORM, DXGI_FORMAT_R10G10B10A2_UNORM, DXGI_FORMAT_R16G16B16A16_FLOAT };
    const char* names[3] = { "R8G8B8A8_UNORM", "R10G10B10A2_UNORM (HDR10)", "R16G16B16A16_FLOAT (scRGB)" };
    for (int i = 0; i < 3; i++)
    {
        WaitIdle(c);
        hr = c.sc->ResizeBuffers(0, 640, 360, fmts[i], 0);
        c.w = 640; c.h = 360; c.fmt = fmts[i]; PrepareBuffers(c); scene(px);
        at(px, 320, 180, &r, &g, &b); stats(&st);
        char what[128]; snprintf(what, sizeof what, "Back buffer %s: point drawn", names[i]);
        snprintf(det, sizeof det, "resize 0x%08lX, centre %d,%d,%d, errors %d", (unsigned long)hr, r, g, b, st.errors);
        Check(SUCCEEDED(hr) && g > 150 && r < 120 && st.errors == 0, what, det);
    }

    // soak: 300 frames, no error, no growth
    WaitIdle(c); c.sc->ResizeBuffers(0, 640, 360, DXGI_FORMAT_B8G8R8A8_UNORM, 0); c.fmt = DXGI_FORMAT_B8G8R8A8_UNORM; PrepareBuffers(c);
    PROCESS_MEMORY_COUNTERS_EX m0 = {}, m1 = {};
    for (int i = 0; i < 330; i++)
    {
        if (i == 30) K32GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&m0, sizeof m0);
        v.now = 10.f + i / 60.f;
        for (int k = 0; k < 4; k++) pts[k].t = v.now - 0.1f;
        points(pts, 4); view(&v, 0); Frame(c, present, nullptr);
    }
    K32GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&m1, sizeof m1);
    stats(&st);
    double growMb = ((double)m1.PrivateUsage - (double)m0.PrivateUsage) / 1048576.0;
    snprintf(det, sizeof det, "frames %d, errors %d, private bytes %+.2f MB over 300 frames, cpu %.2f ms/frame", st.frames, st.errors, growMb, st.cpuMs);
    Check(st.errors == 0 && st.state == 1 && growMb < 8.0, "300-frame soak: no error, no leak", det);

    // shutdown (script reload / game exit): resources freed at the next present, buffers resizable again
    shutdown(); Frame(c, present, nullptr);
    WaitIdle(c);
    hr = c.sc->ResizeBuffers(0, 320, 180, DXGI_FORMAT_UNKNOWN, 0);
    snprintf(det, sizeof det, "api after shutdown %d, resize 0x%08lX", api(), (unsigned long)hr);
    Check(api() == 0 && SUCCEEDED(hr), "Shutdown releases the D3D11On12 device and every buffer reference", det);
    hr = c.dev->GetDeviceRemovedReason();
    snprintf(det, sizeof det, "0x%08lX", (unsigned long)hr);
    Check(hr == S_OK, "Game device never removed (no GPU fault)", det);
    if (iq)
    {
        UINT64 n = iq->GetNumStoredMessages(), errs = 0;
        for (UINT64 i = 0; i < n; i++)
        {
            SIZE_T len = 0; iq->GetMessage(i, nullptr, &len);
            std::vector<char> buf(len); D3D12_MESSAGE* msg = (D3D12_MESSAGE*)buf.data();
            if (SUCCEEDED(iq->GetMessage(i, msg, &len)) && (msg->Severity == D3D12_MESSAGE_SEVERITY_ERROR || msg->Severity == D3D12_MESSAGE_SEVERITY_CORRUPTION))
            { errs++; if (errs <= 5) printf("     debug layer: %s\n", msg->pDescription); }
        }
        snprintf(det, sizeof det, "%llu errors / %llu messages", (unsigned long long)errs, (unsigned long long)n);
        Check(errs == 0, "D3D12 debug layer: no error or corruption reported", det);
    }
    printf(g_fails == 0 ? "ALL D3D12 RENDER TESTS PASS (%d)\n" : "D3D12 RENDER TESTS FAILED: %d of %d\n", g_fails == 0 ? g_checks : g_fails, g_checks);
    return g_fails == 0 ? 0 : 1;
}

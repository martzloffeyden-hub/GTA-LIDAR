// LiDAR V - coeur natif.
//  1) Lancers de rayons en lot : appelle directement l'invocateur de natifs de ScriptHookV (nativeInit/Push/Call).
//     A n'appeler QUE depuis une tache SHVDN executee avec le contexte TLS du thread du jeu.
//  2) Rendu GPU du nuage de points : callback "present" de ScriptHookV, Direct3D 11, etat isole par
//     ID3DDeviceContextState (SwapDeviceContextState) pour ne jamais toucher l'etat du moteur RAGE.
// Compile avec MinGW-w64 (g++), aucune dependance hors Windows (d3dcompiler_47 charge dynamiquement).
#define WIN32_LEAN_AND_MEAN
#define WIDL_EXPLICIT_AGGREGATE_RETURNS   // COM methods returning structs (D3D12 GetDesc, GetAdapterLuid) use the MSVC hidden-pointer ABI
#include <windows.h>
#include <d3d11_1.h>
#include <d3d12.h>
#include <dxgi1_4.h>
#include <d3d11on12.h>   // GTA V Enhanced (DirectX 12): same D3D11 renderer, hosted on the game's D3D12 queue
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <vector>

#define EXPORT extern "C" __declspec(dllexport)

#pragma pack(push, 4)
struct Ray { float ox, oy, oz, ex, ey, ez; };
struct HitRes { int status, hit; float x, y, z, nx, ny, nz; uint32_t mat; int ent; };
struct GPoint { float x, y, z, t; uint32_t a, b; };
struct View {
    float camPos[3]; float now;
    float camF[3];   float decay;
    float camR[3];   float pointPx;
    float camU[3];   float tanHalfY;
    float aspect, nearZ, farZ; uint32_t colorMode;
    float invScreen[2]; float sensorZ; float rangeMax;
    float zLo, zHi, alphaBase; uint32_t flags;
    uint32_t baseIndex, capacity; float dim; float velMax;
    float panelRect[4];
    float sensorPos[3]; float intensityGain;
    float hudRect[4];   // zone (0..1 de l'ecran) laissee au HUD/menu : ni points ni voile
};
struct RenderStats { int state; int frames; int width, height; int live; int capacity; float cpuMs; int errors; };
#pragma pack(pop)

// ------------------------------------------------------------------ journal
static char g_logPath[MAX_PATH] = {0};
static char g_lastError[512] = {0};
static void Log(const char* fmt, ...)
{
    char buf[600];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
    snprintf(g_lastError, sizeof(g_lastError), "%s", buf);
    if (!g_logPath[0]) return;
    FILE* f = fopen(g_logPath, "a");
    if (!f) return;
    SYSTEMTIME st; GetLocalTime(&st);
    fprintf(f, "%02d:%02d:%02d [natif] %s\n", st.wHour, st.wMinute, st.wSecond, buf);
    fclose(f);
}

// GetProcAddress type-safe (passage par void* : evite l'avertissement de conversion de types de fonctions)
template <class T> static T Proc(HMODULE m, const char* name) { return reinterpret_cast<T>(reinterpret_cast<void*>(GetProcAddress(m, name))); }

// ------------------------------------------------------------------ invocateur ScriptHookV
typedef void (*FnInit)(uint64_t);
typedef void (*FnPush)(uint64_t);
typedef uint64_t* (*FnCall)();
typedef void (*PresentCb)(void*);
typedef void (*FnPresentReg)(PresentCb);
static FnInit g_nInit; static FnPush g_nPush; static FnCall g_nCall;
static uint64_t H_START, H_START_SYNC, H_RESULT_MAT, H_WATER;

static inline void PushF(float f) { uint64_t v = 0; memcpy(&v, &f, 4); g_nPush(v); }
static inline void PushI(int i) { g_nPush((uint64_t)(int64_t)i); }
static inline void PushP(const void* p) { g_nPush((uint64_t)(uintptr_t)p); }

struct alignas(8) ScrVec { float x; uint32_t pa; float y; uint32_t pb; float z; uint32_t pc; };

EXPORT void lc_set_natives(uint64_t start, uint64_t startSync, uint64_t resultMat, uint64_t water)
{
    H_START = start; H_START_SYNC = startSync; H_RESULT_MAT = resultMat; H_WATER = water;
}

// Demarre jusqu'a n sondes asynchrones (START_SHAPE_TEST_LOS_PROBE). Retourne le nombre lance :
// la premiere poignee 0 signifie que la reserve de tests de forme du jeu est pleine.
EXPORT int lc_cast(const Ray* r, int n, int flags, int ignore, int options, int* handles)
{
    if (!g_nCall || !H_START) return -1;
    int i = 0;
    for (; i < n; i++)
    {
        g_nInit(H_START);
        PushF(r[i].ox); PushF(r[i].oy); PushF(r[i].oz);
        PushF(r[i].ex); PushF(r[i].ey); PushF(r[i].ez);
        PushI(flags); PushI(ignore); PushI(options);
        int h = (int)*g_nCall();
        handles[i] = h;
        if (h == 0) break;
    }
    return i;
}

static void ReadResult(int handle, HitRes* o)
{
    uint64_t hit = 0, mat = 0, ent = 0;
    ScrVec end = {}, nrm = {};
    g_nInit(H_RESULT_MAT);
    PushI(handle); PushP(&hit); PushP(&end); PushP(&nrm); PushP(&mat); PushP(&ent);
    o->status = (int)*g_nCall();
    o->hit = (int)(uint32_t)hit;
    o->x = end.x; o->y = end.y; o->z = end.z;
    o->nx = nrm.x; o->ny = nrm.y; o->nz = nrm.z;
    o->mat = (uint32_t)mat; o->ent = (int)(uint32_t)ent;
}

// Lit le resultat de chaque poignee : status 0 inexistant, 1 pas pret, 2 pret (la poignee est alors liberee).
EXPORT int lc_collect(const int* handles, int n, HitRes* out)
{
    if (!g_nCall || !H_RESULT_MAT) return -1;
    for (int i = 0; i < n; i++) ReadResult(handles[i], &out[i]);
    return n;
}

// Sondes synchrones (cout sur le thread du script, resultat immediat) : utiles pour le scanner terrestre a l'arret.
EXPORT int lc_cast_sync(const Ray* r, int n, int flags, int ignore, int options, HitRes* out)
{
    if (!g_nCall || !H_START_SYNC || !H_RESULT_MAT) return -1;
    for (int i = 0; i < n; i++)
    {
        g_nInit(H_START_SYNC);
        PushF(r[i].ox); PushF(r[i].oy); PushF(r[i].oz);
        PushF(r[i].ex); PushF(r[i].ey); PushF(r[i].ez);
        PushI(flags); PushI(ignore); PushI(options);
        int h = (int)*g_nCall();
        if (h == 0) { out[i].status = 0; out[i].hit = 0; continue; }
        ReadResult(h, &out[i]);
    }
    return n;
}

// Hauteur d'eau (sans vagues) en lot : NaN si aucun plan d'eau a cet endroit.
EXPORT int lc_water(const float* xy, int n, float refZ, float* out)
{
    if (!g_nCall || !H_WATER) return -1;
    for (int i = 0; i < n; i++)
    {
        uint64_t hv = 0;
        g_nInit(H_WATER);
        PushF(xy[2 * i]); PushF(xy[2 * i + 1]); PushF(refZ); PushP(&hv);
        int ok = (int)*g_nCall();
        float h; memcpy(&h, &hv, 4);
        out[i] = ok ? h : NAN;
    }
    return n;
}

// ------------------------------------------------------------------ rendu
static SRWLOCK g_lock = SRWLOCK_INIT;
static std::vector<GPoint> g_pending;            // points en attente d'envoi au GPU
static View g_views[8]; static int g_viewCount = 0;
static int g_latency = 1;
static std::vector<uint32_t> g_panelPix[2]; static int g_panelW[2] = {0, 0}, g_panelH[2] = {0, 0}; static bool g_panelDirty[2] = {false, false};  // 0 image de distance, 1 HUD
static volatile LONG g_shutdown = 0, g_clear = 0, g_renderOn = 0;
static int g_capacity = 262144;
static RenderStats g_stats = {};

struct Gpu
{
    ID3D11Device* dev; ID3D11DeviceContext* ctx; ID3D11DeviceContext1* ctx1; ID3DDeviceContextState* state;
    ID3D11Buffer* pts; ID3D11ShaderResourceView* ptsSrv; ID3D11Buffer* cb;
    ID3D11VertexShader* vsPoint; ID3D11PixelShader* psPoint;
    ID3D11VertexShader* vsFull; ID3D11PixelShader* psFull;
    ID3D11VertexShader* vsPanel; ID3D11PixelShader* psPanel;
    ID3D11BlendState* blend; ID3D11DepthStencilState* dsOn; ID3D11DepthStencilState* dsOff;
    ID3D11RasterizerState* rs; ID3D11SamplerState* samp;
    ID3D11Texture2D* panelTex[2]; ID3D11ShaderResourceView* panelSrv[2]; int panelW[2], panelH[2];
    void* bbPtr; ID3D11RenderTargetView* rtv; ID3D11Texture2D* depth; ID3D11DepthStencilView* dsv;
    UINT w, h; DXGI_SAMPLE_DESC samples;
    int capacity; uint32_t write; uint64_t total;
    bool failed;
    int api;                                   // 0 none, 11 game is D3D11 (Legacy), 12 game is D3D12 (Enhanced, via D3D11On12)
    ID3D11On12Device* on12; ID3D12CommandQueue* queue;
};
static char g_gpuName[128] = {0};
static Gpu G = {};

struct Batch { float t; uint64_t totalAfter; };
static Batch g_batches[8192]; static int g_batchHead = 0, g_batchCount = 0; static uint64_t g_baseTotal = 0;  // totalAfter du dernier lot elague

template <class T> static void SafeRelease(T*& p) { if (p) { p->Release(); p = nullptr; } }

static const char* kShader = R"HLSL(
struct Pt { float3 p; float t; uint a; uint b; };
StructuredBuffer<Pt> pts : register(t0);
Texture2D panelTex : register(t1);
SamplerState samp : register(s0);
cbuffer CB : register(b0)
{
    float3 camPos; float now;
    float3 camF; float decay;
    float3 camR; float pointPx;
    float3 camU; float tanHalfY;
    float aspect; float nearZ; float farZ; uint colorMode;
    float2 invScreen; float sensorZ; float rangeMax;
    float zLo; float zHi; float alphaBase; uint flags;
    uint baseIndex; uint capacity; float dim; float velMax;
    float4 panelRect;
    float3 sensorPos; float intensityGain;
    float4 hudRect;
};
struct VSOut { float4 pos : SV_Position; float4 col : COLOR0; float2 uv : TEXCOORD0; };

float3 turbo(float x)
{
    x = saturate(x);
    const float4 kR4 = float4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    const float4 kG4 = float4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    const float4 kB4 = float4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    const float2 kR2 = float2(-152.94239396, 59.28637943);
    const float2 kG2 = float2(4.27729857, 2.82956604);
    const float2 kB2 = float2(-89.90310912, 27.34824973);
    float4 v4 = float4(1.0, x, x * x, x * x * x);
    float2 v2 = v4.zw * v4.z;
    return saturate(float3(dot(v4, kR4) + dot(v2, kR2), dot(v4, kG4) + dot(v2, kG2), dot(v4, kB4) + dot(v2, kB2)));
}
float3 hue(float h) { h = frac(h) * 6.0; return saturate(float3(abs(h - 3.0) - 1.0, 2.0 - abs(h - 2.0), 2.0 - abs(h - 4.0))); }
float3 kindColor(uint k, float inten)
{
    if (k == 0) return lerp(float3(0.35, 0.38, 0.42), float3(1.0, 1.0, 1.0), saturate(inten));
    if (k == 1) return float3(0.1, 0.95, 1.0);   // vitre
    if (k == 2) return float3(0.2, 0.9, 0.25);   // feuillage
    if (k == 3) return float3(0.1, 0.3, 1.0);    // eau
    if (k == 4) return float3(0.55, 0.75, 1.0);  // pluie
    if (k == 5) return float3(0.75, 0.7, 0.85);  // brouillard
    if (k == 6) return float3(1.0, 1.0, 1.0);    // neige
    if (k == 7) return float3(0.3, 1.0, 0.85);   // projections d'eau
    if (k == 8) return float3(0.85, 0.55, 0.25); // poussiere
    if (k == 9) return float3(1.0, 0.92, 0.2);   // soleil
    if (k == 10) return float3(1.0, 0.25, 0.9);  // halo retro
    if (k == 11) return float3(1.0, 0.15, 0.1);  // pixel mixte
    if (k == 12) return float3(0.3, 0.3, 0.3);   // vehicule porteur
    if (k == 13) return float3(1.0, 0.5, 0.6);   // fausse alarme
    if (k == 14) return float3(0.55, 0.55, 0.55);// fumee
    return float3(1.0, 1.0, 0.6);                // retroreflecteur
}

VSOut VSPoint(uint vid : SV_VertexID, uint iid : SV_InstanceID)
{
    VSOut o;
    Pt q = pts[(baseIndex + iid) % capacity];
    float age = now - q.t;
    float3 d = q.p - camPos;
    float zc = dot(d, camF);
    o.uv = float2((vid & 1) ? 1.0 : -1.0, (vid & 2) ? 1.0 : -1.0);
    if (age < -0.05 || age > decay || zc < nearZ) { o.pos = float4(0, 0, -1, 1); o.col = 0; return o; }
    float sx = 1.0 / (tanHalfY * aspect), sy = 1.0 / tanHalfY;
    float4 c = float4(dot(d, camR) * sx, dot(d, camU) * sy, (zc - nearZ) * farZ / (farZ - nearZ), zc);
    c.xy += o.uv * pointPx * invScreen * c.w;   // pointPx = diametre en pixels
    o.pos = c;
    uint inten = q.a & 255u, ring = (q.a >> 8) & 255u, kind = (q.a >> 16) & 15u, ret = (q.a >> 20) & 3u, cls = q.a >> 24;
    float range = f16tof32(q.b & 0xFFFFu), vel = f16tof32(q.b >> 16);
    float fi = inten <= 100u ? 0.8 * sqrt(inten / 100.0) : 0.8 + (inten - 100u) / 775.0;
    float3 col;
    if (colorMode == 0) col = turbo(saturate(fi * intensityGain));
    else if (colorMode == 1) col = turbo((q.p.z - sensorZ - zLo) / (zHi - zLo));
    else if (colorMode == 2) col = turbo(range / rangeMax);
    else if (colorMode == 3) col = hue(ring * 0.618034);
    else if (colorMode == 4) col = kindColor(kind, fi);
    else if (colorMode == 5) { float v = clamp(vel / velMax, -1.0, 1.0); col = v < 0 ? lerp(float3(0.85, 0.85, 0.85), float3(0.1, 0.35, 1.0), -v) : lerp(float3(0.85, 0.85, 0.85), float3(1.0, 0.15, 0.1), v); }
    else if (colorMode == 6) col = hue(cls * 0.137 + 0.05) * 0.85 + 0.15;
    else col = float3(0.15, 1.0, 0.35) * (0.25 + 0.75 * saturate(fi * intensityGain));
    if (ret == 1u && colorMode != 4) col *= 0.7;
    float fade = decay > 1e6 ? 1.0 : pow(saturate(1.0 - age / decay), 0.6);
    o.col = float4(col, alphaBase * fade);
    return o;
}
bool InHud(float4 p)
{
    float2 q = p.xy * invScreen;
    return q.x >= hudRect.x && q.x <= hudRect.z && q.y >= hudRect.y && q.y <= hudRect.w;
}
float4 PSPoint(VSOut i) : SV_Target
{
    if ((flags & 1u) != 0u && dot(i.uv, i.uv) > 1.0) discard;
    if (InHud(i.pos)) discard;
    return i.col;
}
VSOut VSFull(uint vid : SV_VertexID)
{
    VSOut o;
    float2 p = float2((vid == 1) ? 3.0 : -1.0, (vid == 2) ? 3.0 : -1.0);
    o.pos = float4(p, 0.5, 1.0); o.col = float4(0.0, 0.012, 0.03, dim); o.uv = 0;
    return o;
}
float4 PSFull(VSOut i) : SV_Target { if (InHud(i.pos)) discard; return i.col; }
VSOut VSPanel(uint vid : SV_VertexID)
{
    VSOut o;
    float2 t = float2((vid & 1) ? 1.0 : 0.0, (vid & 2) ? 1.0 : 0.0);
    o.pos = float4(lerp(panelRect.x, panelRect.z, t.x), lerp(panelRect.y, panelRect.w, t.y), 0.0, 1.0);
    o.uv = float2(t.x, 1.0 - t.y); o.col = 1;
    return o;
}
float4 PSPanel(VSOut i) : SV_Target { float4 c = panelTex.Sample(samp, i.uv); return float4(c.rgb, c.a * 0.94); }
)HLSL";

typedef HRESULT (WINAPI* FnCompile)(LPCVOID, SIZE_T, LPCSTR, const void*, void*, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob**, ID3DBlob**);
static FnCompile g_compile;

static ID3DBlob* Compile(const char* entry, const char* target)
{
    if (!g_compile)
    {
        HMODULE m = LoadLibraryA("d3dcompiler_47.dll");
        if (!m) m = LoadLibraryA("d3dcompiler_46.dll");
        if (m) g_compile = Proc<FnCompile>(m, "D3DCompile");
        if (!g_compile) { Log("D3DCompile introuvable"); return nullptr; }
    }
    ID3DBlob* code = nullptr; ID3DBlob* err = nullptr;
    HRESULT hr = g_compile(kShader, strlen(kShader), "lidar", nullptr, nullptr, entry, target, 1 << 11 /*OPTIMIZATION_LEVEL3*/, 0, &code, &err);
    if (FAILED(hr))
    {
        Log("Shader %s %s : %s", entry, target, err ? (const char*)err->GetBufferPointer() : "erreur");
        SafeRelease(err);
        return nullptr;
    }
    SafeRelease(err);
    return code;
}

static void ReleaseTargets()
{
    SafeRelease(G.rtv); SafeRelease(G.dsv); SafeRelease(G.depth);
    G.bbPtr = nullptr; G.w = G.h = 0;
}

static void ReleaseAll()
{
    ReleaseTargets();
    SafeRelease(G.pts); SafeRelease(G.ptsSrv); SafeRelease(G.cb);
    SafeRelease(G.vsPoint); SafeRelease(G.psPoint); SafeRelease(G.vsFull); SafeRelease(G.psFull);
    SafeRelease(G.vsPanel); SafeRelease(G.psPanel);
    SafeRelease(G.blend); SafeRelease(G.dsOn); SafeRelease(G.dsOff); SafeRelease(G.rs); SafeRelease(G.samp);
    for (int i = 0; i < 2; i++) { SafeRelease(G.panelTex[i]); SafeRelease(G.panelSrv[i]); G.panelW[i] = G.panelH[i] = 0; }
    if (G.api == 12 && G.ctx) { G.ctx->ClearState(); G.ctx->Flush(); }   // 11on12: hand every reference back before the device dies
    SafeRelease(G.state); SafeRelease(G.ctx1); SafeRelease(G.ctx); SafeRelease(G.on12); SafeRelease(G.dev); SafeRelease(G.queue);
    G.api = 0;
}

static bool CreateResources(ID3D11Device* dev)
{
    HRESULT hr;
    const char* vt = dev->GetFeatureLevel() >= D3D_FEATURE_LEVEL_11_0 ? "vs_5_0" : "vs_4_0";
    const char* pt = dev->GetFeatureLevel() >= D3D_FEATURE_LEVEL_11_0 ? "ps_5_0" : "ps_4_0";
    struct { const char* e; bool vs; void** out; } list[] = {
        { "VSPoint", true, (void**)&G.vsPoint }, { "PSPoint", false, (void**)&G.psPoint },
        { "VSFull", true, (void**)&G.vsFull }, { "PSFull", false, (void**)&G.psFull },
        { "VSPanel", true, (void**)&G.vsPanel }, { "PSPanel", false, (void**)&G.psPanel } };
    for (auto& s : list)
    {
        ID3DBlob* b = Compile(s.e, s.vs ? vt : pt);
        if (!b) return false;
        hr = s.vs ? dev->CreateVertexShader(b->GetBufferPointer(), b->GetBufferSize(), nullptr, (ID3D11VertexShader**)s.out)
                  : dev->CreatePixelShader(b->GetBufferPointer(), b->GetBufferSize(), nullptr, (ID3D11PixelShader**)s.out);
        b->Release();
        if (FAILED(hr)) { Log("Creation shader %s : 0x%08lX", s.e, (unsigned long)hr); return false; }
    }
    D3D11_BUFFER_DESC bd = {};
    bd.ByteWidth = (UINT)(sizeof(GPoint) * G.capacity);
    bd.Usage = D3D11_USAGE_DEFAULT;
    bd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
    bd.StructureByteStride = sizeof(GPoint);
    if (FAILED(hr = dev->CreateBuffer(&bd, nullptr, &G.pts))) { Log("Tampon points : 0x%08lX", (unsigned long)hr); return false; }
    D3D11_SHADER_RESOURCE_VIEW_DESC sd = {};
    sd.Format = DXGI_FORMAT_UNKNOWN;
    sd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
    sd.Buffer.FirstElement = 0; sd.Buffer.NumElements = (UINT)G.capacity;
    if (FAILED(hr = dev->CreateShaderResourceView(G.pts, &sd, &G.ptsSrv))) { Log("SRV points : 0x%08lX", (unsigned long)hr); return false; }
    D3D11_BUFFER_DESC cbd = {};
    cbd.ByteWidth = (UINT)((sizeof(View) + 15) & ~15u);
    cbd.Usage = D3D11_USAGE_DYNAMIC; cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(hr = dev->CreateBuffer(&cbd, nullptr, &G.cb))) { Log("Tampon constantes : 0x%08lX", (unsigned long)hr); return false; }
    D3D11_BLEND_DESC bl = {};
    bl.RenderTarget[0].BlendEnable = TRUE;
    bl.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA; bl.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA; bl.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ZERO; bl.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ONE; bl.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_RED | D3D11_COLOR_WRITE_ENABLE_GREEN | D3D11_COLOR_WRITE_ENABLE_BLUE;
    if (FAILED(dev->CreateBlendState(&bl, &G.blend))) return false;
    D3D11_DEPTH_STENCIL_DESC ds = {};
    ds.DepthEnable = TRUE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; ds.DepthFunc = D3D11_COMPARISON_LESS;
    if (FAILED(dev->CreateDepthStencilState(&ds, &G.dsOn))) return false;
    ds.DepthEnable = FALSE; ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(dev->CreateDepthStencilState(&ds, &G.dsOff))) return false;
    D3D11_RASTERIZER_DESC rd = {};
    rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = TRUE;
    if (FAILED(dev->CreateRasterizerState(&rd, &G.rs))) return false;
    D3D11_SAMPLER_DESC sm = {};
    sm.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sm.AddressU = sm.AddressV = sm.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sm.MaxLOD = D3D11_FLOAT32_MAX;
    if (FAILED(dev->CreateSamplerState(&sm, &G.samp))) return false;
    G.write = 0; G.total = 0;
    return true;
}

static DXGI_FORMAT RtvFormat(DXGI_FORMAT f)
{
    switch (f)
    {
        case DXGI_FORMAT_R8G8B8A8_TYPELESS: return DXGI_FORMAT_R8G8B8A8_UNORM;
        case DXGI_FORMAT_B8G8R8A8_TYPELESS: return DXGI_FORMAT_B8G8R8A8_UNORM;
        case DXGI_FORMAT_R10G10B10A2_TYPELESS: return DXGI_FORMAT_R10G10B10A2_UNORM;
        case DXGI_FORMAT_R16G16B16A16_TYPELESS: return DXGI_FORMAT_R16G16B16A16_FLOAT;
        default: return f;
    }
}

static bool EnsureTargets(ID3D11Texture2D* bb)
{
    D3D11_TEXTURE2D_DESC d; bb->GetDesc(&d);
    if (G.rtv && G.bbPtr == (void*)bb && G.w == d.Width && G.h == d.Height) return true;
    ReleaseTargets();
    D3D11_RENDER_TARGET_VIEW_DESC rv = {};
    rv.Format = RtvFormat(d.Format);
    rv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_RTV_DIMENSION_TEXTURE2DMS : D3D11_RTV_DIMENSION_TEXTURE2D;
    HRESULT hr = G.dev->CreateRenderTargetView(bb, &rv, &G.rtv);
    if (FAILED(hr)) { Log("RTV ecran 0x%08lX (format %d)", (unsigned long)hr, (int)d.Format); return false; }
    D3D11_TEXTURE2D_DESC dd = {};
    dd.Width = d.Width; dd.Height = d.Height; dd.MipLevels = 1; dd.ArraySize = 1;
    dd.Format = DXGI_FORMAT_D32_FLOAT; dd.SampleDesc = d.SampleDesc; dd.Usage = D3D11_USAGE_DEFAULT; dd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    if (FAILED(hr = G.dev->CreateTexture2D(&dd, nullptr, &G.depth))) { Log("Profondeur 0x%08lX", (unsigned long)hr); return false; }
    D3D11_DEPTH_STENCIL_VIEW_DESC dv = {};
    dv.Format = DXGI_FORMAT_D32_FLOAT;
    dv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
    if (FAILED(hr = G.dev->CreateDepthStencilView(G.depth, &dv, &G.dsv))) { Log("DSV 0x%08lX", (unsigned long)hr); return false; }
    G.bbPtr = (void*)bb; G.w = d.Width; G.h = d.Height; G.samples = d.SampleDesc;
    Log("Cible de rendu %ux%u format %d MSAA %u", d.Width, d.Height, (int)d.Format, d.SampleDesc.Count);
    return true;
}

// D3D12 path: the wrapped back buffer is a new object every frame, so the RTV is per frame; the depth buffer is kept
// as long as the size does not change. No view on a wrapped resource survives the frame (ResizeBuffers must succeed).
static bool EnsureTargets12(ID3D11Texture2D* bb)
{
    D3D11_TEXTURE2D_DESC d; bb->GetDesc(&d);
    HRESULT hr;
    if (!G.depth || G.w != d.Width || G.h != d.Height || G.samples.Count != d.SampleDesc.Count)
    {
        SafeRelease(G.dsv); SafeRelease(G.depth);
        D3D11_TEXTURE2D_DESC dd = {};
        dd.Width = d.Width; dd.Height = d.Height; dd.MipLevels = 1; dd.ArraySize = 1;
        dd.Format = DXGI_FORMAT_D32_FLOAT; dd.SampleDesc = d.SampleDesc; dd.Usage = D3D11_USAGE_DEFAULT; dd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        if (FAILED(hr = G.dev->CreateTexture2D(&dd, nullptr, &G.depth))) { Log("Depth (D3D12 path) 0x%08lX", (unsigned long)hr); return false; }
        D3D11_DEPTH_STENCIL_VIEW_DESC dv = {};
        dv.Format = DXGI_FORMAT_D32_FLOAT;
        dv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
        if (FAILED(hr = G.dev->CreateDepthStencilView(G.depth, &dv, &G.dsv))) { Log("DSV (D3D12 path) 0x%08lX", (unsigned long)hr); return false; }
        G.w = d.Width; G.h = d.Height; G.samples = d.SampleDesc;
        Log("Render target (D3D12 path) %ux%u format %d", d.Width, d.Height, (int)d.Format);
    }
    SafeRelease(G.rtv);
    D3D11_RENDER_TARGET_VIEW_DESC rv = {};
    rv.Format = RtvFormat(d.Format);
    rv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_RTV_DIMENSION_TEXTURE2DMS : D3D11_RTV_DIMENSION_TEXTURE2D;
    if (FAILED(hr = G.dev->CreateRenderTargetView(bb, &rv, &G.rtv))) { Log("RTV (D3D12 path) 0x%08lX (format %d)", (unsigned long)hr, (int)d.Format); return false; }
    G.bbPtr = (void*)bb;
    return true;
}

// Envoie au GPU les points en attente (anneau), met a jour la fenetre de remanence.
static void Upload(float now)
{
    static std::vector<GPoint> local;
    local.clear();
    bool panel = false;
    AcquireSRWLockExclusive(&g_lock);
    local.swap(g_pending);
    if (g_panelDirty[0] || g_panelDirty[1]) panel = true;
    ReleaseSRWLockExclusive(&g_lock);
    if (InterlockedExchange(&g_clear, 0)) { G.write = 0; G.total = 0; g_batchCount = 0; g_batchHead = 0; g_baseTotal = 0; }
    size_t n = local.size();
    if (n > (size_t)G.capacity) { local.erase(local.begin(), local.begin() + (n - G.capacity)); n = local.size(); }
    size_t done = 0;
    while (done < n)
    {
        size_t chunk = n - done;
        if (chunk > (size_t)G.capacity - G.write) chunk = G.capacity - G.write;
        D3D11_BOX box = { (UINT)(G.write * sizeof(GPoint)), 0, 0, (UINT)((G.write + chunk) * sizeof(GPoint)), 1, 1 };
        G.ctx->UpdateSubresource(G.pts, 0, &box, &local[done], 0, 0);
        G.write = (uint32_t)((G.write + chunk) % G.capacity);
        done += chunk;
    }
    if (n)
    {
        G.total += n;
        float tmax = local[0].t;
        for (size_t i = 1; i < n; i++) if (local[i].t > tmax) tmax = local[i].t;
        int idx = (g_batchHead + g_batchCount) % 8192;
        if (g_batchCount == 8192) { g_baseTotal = g_batches[g_batchHead].totalAfter; g_batchHead = (g_batchHead + 1) % 8192; g_batchCount--; idx = (g_batchHead + g_batchCount) % 8192; }
        g_batches[idx].t = tmax; g_batches[idx].totalAfter = G.total;
        g_batchCount++;
    }
    if (panel)
    {
        AcquireSRWLockExclusive(&g_lock);
        for (int k = 0; k < 2; k++)
        {
            if (!g_panelDirty[k]) continue;
            int w = g_panelW[k], h = g_panelH[k];
            if (w > 0 && h > 0 && (w != G.panelW[k] || h != G.panelH[k]))
            {
                SafeRelease(G.panelSrv[k]); SafeRelease(G.panelTex[k]);
                D3D11_TEXTURE2D_DESC td = {};
                td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
                td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
                if (SUCCEEDED(G.dev->CreateTexture2D(&td, nullptr, &G.panelTex[k])))
                    G.dev->CreateShaderResourceView(G.panelTex[k], nullptr, &G.panelSrv[k]);
                G.panelW[k] = w; G.panelH[k] = h;
            }
            if (G.panelTex[k] && w == G.panelW[k] && h == G.panelH[k] && (int)g_panelPix[k].size() >= w * h)
                G.ctx->UpdateSubresource(G.panelTex[k], 0, nullptr, g_panelPix[k].data(), w * 4, 0);
            g_panelDirty[k] = false;
        }
        ReleaseSRWLockExclusive(&g_lock);
    }
    (void)now;
}

// ------------------------------------------------------------------ capture d'ecran (banc d'essai en jeu)
static char g_capPath[MAX_PATH] = {0};
static volatile LONG g_capReq = 0;

static void WriteBmp(const char* path, const uint8_t* src, UINT pitch, UINT w, UINT h, DXGI_FORMAT f)
{
    FILE* o = fopen(path, "wb");
    if (!o) { Log("Capture : ecriture impossible %s", path); return; }
    UINT row = (w * 3 + 3) & ~3u, size = row * h;
    uint8_t hdr[54] = { 'B', 'M' };
    uint32_t v;
    v = 54 + size; memcpy(hdr + 2, &v, 4); v = 54; memcpy(hdr + 10, &v, 4); v = 40; memcpy(hdr + 14, &v, 4);
    memcpy(hdr + 18, &w, 4); memcpy(hdr + 22, &h, 4); hdr[26] = 1; hdr[28] = 24; memcpy(hdr + 34, &size, 4);
    fwrite(hdr, 1, 54, o);
    std::vector<uint8_t> line(row, 0);
    bool bgra = f == DXGI_FORMAT_B8G8R8A8_UNORM || f == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB || f == DXGI_FORMAT_B8G8R8A8_TYPELESS || f == DXGI_FORMAT_B8G8R8X8_UNORM;
    bool r10 = f == DXGI_FORMAT_R10G10B10A2_UNORM || f == DXGI_FORMAT_R10G10B10A2_TYPELESS;
    for (UINT y = 0; y < h; y++)
    {
        const uint8_t* s = src + (size_t)(h - 1 - y) * pitch;
        for (UINT x = 0; x < w; x++)
        {
            uint8_t r, g, b;
            if (r10) { uint32_t q; memcpy(&q, s + 4 * x, 4); r = (uint8_t)((q & 1023) >> 2); g = (uint8_t)(((q >> 10) & 1023) >> 2); b = (uint8_t)(((q >> 20) & 1023) >> 2); }
            else if (bgra) { b = s[4 * x]; g = s[4 * x + 1]; r = s[4 * x + 2]; }
            else { r = s[4 * x]; g = s[4 * x + 1]; b = s[4 * x + 2]; }
            line[3 * x] = b; line[3 * x + 1] = g; line[3 * x + 2] = r;
        }
        fwrite(line.data(), 1, row, o);
    }
    fclose(o);
}

static void DoCapture(ID3D11Texture2D* bb)
{
    D3D11_TEXTURE2D_DESC d; bb->GetDesc(&d);
    UINT bpp = (d.Format == DXGI_FORMAT_R16G16B16A16_FLOAT || d.Format == DXGI_FORMAT_R16G16B16A16_TYPELESS) ? 8 : 4;
    if (bpp != 4) { Log("Capture : format %d non pris en charge", (int)d.Format); return; }
    ID3D11Texture2D* src = bb; ID3D11Texture2D* resolved = nullptr;
    if (d.SampleDesc.Count > 1)
    {
        D3D11_TEXTURE2D_DESC rd = d; rd.SampleDesc.Count = 1; rd.SampleDesc.Quality = 0; rd.BindFlags = 0; rd.MiscFlags = 0;
        if (FAILED(G.dev->CreateTexture2D(&rd, nullptr, &resolved))) return;
        G.ctx->ResolveSubresource(resolved, 0, bb, 0, RtvFormat(d.Format));
        src = resolved;
    }
    D3D11_TEXTURE2D_DESC sd = d;
    sd.SampleDesc.Count = 1; sd.SampleDesc.Quality = 0; sd.Usage = D3D11_USAGE_STAGING; sd.BindFlags = 0; sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ; sd.MiscFlags = 0;
    ID3D11Texture2D* st = nullptr;
    if (SUCCEEDED(G.dev->CreateTexture2D(&sd, nullptr, &st)))
    {
        G.ctx->CopyResource(st, src);
        D3D11_MAPPED_SUBRESOURCE m;
        if (SUCCEEDED(G.ctx->Map(st, 0, D3D11_MAP_READ, 0, &m)))
        {
            WriteBmp(g_capPath, (const uint8_t*)m.pData, m.RowPitch, d.Width, d.Height, d.Format);
            G.ctx->Unmap(st, 0);
            Log("Capture %ux%u -> %s", d.Width, d.Height, g_capPath);
        }
        st->Release();
    }
    SafeRelease(resolved);
}

static uint32_t LiveWindow(float now, float decay, uint32_t* base)
{
    uint64_t start = G.total;
    if (decay > 1e6f) start = G.total > (uint64_t)G.capacity ? G.total - G.capacity : 0;
    else
    {
        // plus ancien lot encore visible : les lots sont chronologiques
        uint64_t prevTotal = g_baseTotal;
        bool found = false;
        for (int i = 0; i < g_batchCount; i++)
        {
            const Batch& b = g_batches[(g_batchHead + i) % 8192];
            if (b.t >= now - decay) { start = prevTotal; found = true; break; }
            prevTotal = b.totalAfter;
        }
        if (!found) start = G.total;
        while (g_batchCount > 0 && g_batches[g_batchHead].t < now - decay - 1.0f) { g_baseTotal = g_batches[g_batchHead].totalAfter; g_batchHead = (g_batchHead + 1) % 8192; g_batchCount--; }
    }
    if (G.total - start > (uint64_t)G.capacity) start = G.total - G.capacity;
    *base = (uint32_t)(start % (uint64_t)G.capacity);
    return (uint32_t)(G.total - start);
}

static void Draw(const View& vin, UINT w, UINT h)
{
    View v = vin;
    if (v.aspect <= 0.f) v.aspect = (float)w / (float)h;
    v.invScreen[0] = 1.0f / (float)w; v.invScreen[1] = 1.0f / (float)h;
    v.capacity = (uint32_t)G.capacity;
    uint32_t live = LiveWindow(v.now, v.decay, &v.baseIndex);
    g_stats.live = (int)live;
    D3D11_MAPPED_SUBRESOURCE m;
    if (FAILED(G.ctx->Map(G.cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) return;
    memcpy(m.pData, &v, sizeof(View));
    G.ctx->Unmap(G.cb, 0);

    D3D11_VIEWPORT vp = { 0.f, 0.f, (float)w, (float)h, 0.f, 1.f };
    G.ctx->RSSetViewports(1, &vp);
    G.ctx->RSSetState(G.rs);
    G.ctx->OMSetRenderTargets(1, &G.rtv, G.dsv);
    float bf[4] = { 0, 0, 0, 0 };
    G.ctx->OMSetBlendState(G.blend, bf, 0xFFFFFFFF);
    G.ctx->IASetInputLayout(nullptr);
    G.ctx->VSSetConstantBuffers(0, 1, &G.cb);
    G.ctx->PSSetConstantBuffers(0, 1, &G.cb);
    G.ctx->ClearDepthStencilView(G.dsv, D3D11_CLEAR_DEPTH, 1.0f, 0);
    if (v.dim > 0.001f)
    {
        G.ctx->OMSetDepthStencilState(G.dsOff, 0);
        G.ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        G.ctx->VSSetShader(G.vsFull, nullptr, 0); G.ctx->PSSetShader(G.psFull, nullptr, 0);
        G.ctx->Draw(3, 0);
    }
    if (live > 0)
    {
        G.ctx->OMSetDepthStencilState(G.dsOn, 0);
        G.ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
        G.ctx->VSSetShader(G.vsPoint, nullptr, 0); G.ctx->PSSetShader(G.psPoint, nullptr, 0);
        G.ctx->VSSetShaderResources(0, 1, &G.ptsSrv);
        G.ctx->DrawInstanced(4, live, 0, 0);
    }
    for (int k = 0; k < 2; k++)
    {
        if (!(v.flags & (k == 0 ? 2u : 4u)) || !G.panelSrv[k]) continue;
        if (k == 1)
        {
            // HUD : meme rectangle que la zone d'exclusion (0..1 ecran, y vers le bas) -> NDC
            v.panelRect[0] = 2.f * v.hudRect[0] - 1.f; v.panelRect[2] = 2.f * v.hudRect[2] - 1.f;
            v.panelRect[1] = 1.f - 2.f * v.hudRect[3]; v.panelRect[3] = 1.f - 2.f * v.hudRect[1];
            if (FAILED(G.ctx->Map(G.cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) return;
            memcpy(m.pData, &v, sizeof(View));
            G.ctx->Unmap(G.cb, 0);
        }
        G.ctx->OMSetDepthStencilState(G.dsOff, 0);
        G.ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
        G.ctx->VSSetShader(G.vsPanel, nullptr, 0); G.ctx->PSSetShader(G.psPanel, nullptr, 0);
        G.ctx->PSSetShaderResources(1, 1, &G.panelSrv[k]);
        G.ctx->PSSetSamplers(0, 1, &G.samp);
        G.ctx->Draw(4, 0);
    }
}

static bool PickView(View* out)
{
    AcquireSRWLockShared(&g_lock);
    bool ok = g_viewCount > 0;
    if (ok)
    {
        int lag = g_latency; if (lag > g_viewCount - 1) lag = g_viewCount - 1; if (lag < 0) lag = 0;
        *out = g_views[(g_viewCount - 1 - lag) % 8];
        out->now = g_views[(g_viewCount - 1) % 8].now;   // le temps reste le plus recent (remanence)
    }
    ReleaseSRWLockShared(&g_lock);
    return ok;
}

// Rendu complet sur une texture "ecran" : partage par le callback du jeu et le banc d'essai hors jeu.
static void RenderTo(ID3D11Texture2D* bb)
{
    LARGE_INTEGER f, a, b; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&a);
    View v;
    if (!PickView(&v)) return;
    if (!(G.api == 12 ? EnsureTargets12(bb) : EnsureTargets(bb))) { G.failed = true; return; }
    ID3DDeviceContextState* prev = nullptr;
    if (G.state) G.ctx1->SwapDeviceContextState(G.state, &prev);   // D3D11 game: isolate from RAGE's state. D3D12: the device is ours alone
    Upload(v.now);
    if (InterlockedCompareExchange(&g_renderOn, 0, 0)) Draw(v, G.w, G.h);
    if (InterlockedExchange(&g_capReq, 0)) DoCapture(bb);
    if (G.state) G.ctx1->SwapDeviceContextState(prev, nullptr);
    SafeRelease(prev);
    QueryPerformanceCounter(&b);
    g_stats.cpuMs = (float)((b.QuadPart - a.QuadPart) * 1000.0 / f.QuadPart);
    g_stats.frames++; g_stats.width = (int)G.w; g_stats.height = (int)G.h;
}

static bool InitDevice(ID3D11Device* dev)
{
    G.dev = dev; dev->AddRef();
    dev->GetImmediateContext(&G.ctx);
    if (FAILED(G.ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), (void**)&G.ctx1))) { Log("ID3D11DeviceContext1 indisponible"); return false; }
    ID3D11Device1* dev1 = nullptr;
    if (FAILED(dev->QueryInterface(__uuidof(ID3D11Device1), (void**)&dev1))) { Log("ID3D11Device1 indisponible"); return false; }
    D3D_FEATURE_LEVEL fl = dev->GetFeatureLevel(), chosen;
    UINT flags = (dev->GetCreationFlags() & D3D11_CREATE_DEVICE_SINGLETHREADED) ? D3D11_1_CREATE_DEVICE_CONTEXT_STATE_SINGLETHREADED : 0;
    HRESULT hr = dev1->CreateDeviceContextState(flags, &fl, 1, D3D11_SDK_VERSION, __uuidof(ID3D11Device), &chosen, &G.state);
    dev1->Release();
    if (FAILED(hr)) { Log("CreateDeviceContextState 0x%08lX", (unsigned long)hr); return false; }
    // les ressources sont creees dans notre etat isole
    ID3DDeviceContextState* prev = nullptr;
    G.ctx1->SwapDeviceContextState(G.state, &prev);
    bool ok = CreateResources(dev);
    G.ctx1->SwapDeviceContextState(prev, nullptr);
    SafeRelease(prev);
    if (ok) Log("GPU pret : niveau %X, capacite %d points (%d Ko)", (unsigned)fl, G.capacity, (int)(G.capacity * sizeof(GPoint) / 1024));
    return ok;
}

// Adapter name for diagnostic reports (D3D11: from the device; D3D12: from the device LUID).
static void AdapterName(IDXGIAdapter* a)
{
    DXGI_ADAPTER_DESC d;
    if (a && SUCCEEDED(a->GetDesc(&d))) WideCharToMultiByte(CP_UTF8, 0, d.Description, -1, g_gpuName, sizeof(g_gpuName), nullptr, nullptr);
}

static void AdapterNameFromLuid(LUID luid)
{
    typedef HRESULT (WINAPI* FnFactory)(REFIID, void**);
    HMODULE dxgi = GetModuleHandleA("dxgi.dll");
    FnFactory make = dxgi ? Proc<FnFactory>(dxgi, "CreateDXGIFactory1") : nullptr;
    IDXGIFactory4* f = nullptr; IDXGIAdapter* a = nullptr;
    if (make && SUCCEEDED(make(__uuidof(IDXGIFactory4), (void**)&f)) && SUCCEEDED(f->EnumAdapterByLuid(luid, __uuidof(IDXGIAdapter), (void**)&a))) AdapterName(a);
    SafeRelease(a); SafeRelease(f);
}

// D3D12 swap chains do not hand out the queue they present on (GetDevice(ID3D12CommandQueue) fails, measured by
// tests/RenderTest12). Standard overlay technique: patch ID3D12CommandQueue::ExecuteCommandLists in the runtime's vtable
// (shared by every queue) and note the DIRECT queue(s) of the game's device. The hook only records a pointer.
typedef void (STDMETHODCALLTYPE* FnExecLists)(ID3D12CommandQueue*, UINT, ID3D12CommandList* const*);
static FnExecLists g_origExec = nullptr;
static ID3D12Device* g_hookDevice = nullptr;
static ID3D12CommandQueue* volatile g_gameQueue = nullptr;
static ID3D12CommandQueue* g_seenQueues[16]; static volatile LONG g_seenCount = 0, g_directQueues = 0;
static SRWLOCK g_hookLock = SRWLOCK_INIT;
static bool g_hookInstalled = false; static int g_waitFrames = 0;

static void STDMETHODCALLTYPE HookExecuteCommandLists(ID3D12CommandQueue* q, UINT n, ID3D12CommandList* const* lists)
{
    if (q != g_gameQueue)
    {
        AcquireSRWLockExclusive(&g_hookLock);
        bool seen = false;
        for (LONG i = 0; i < g_seenCount; i++) if (g_seenQueues[i] == q) { seen = true; break; }
        if (!seen && g_seenCount < 16)
        {
            g_seenQueues[g_seenCount++] = q;
            ID3D12Device* d = nullptr;
            D3D12_COMMAND_QUEUE_DESC qd = q->GetDesc();
            if (qd.Type == D3D12_COMMAND_LIST_TYPE_DIRECT && SUCCEEDED(q->GetDevice(__uuidof(ID3D12Device), (void**)&d)) && d == g_hookDevice)
            {
                g_directQueues++;
                if (!g_gameQueue) g_gameQueue = q;
            }
            SafeRelease(d);
        }
        ReleaseSRWLockExclusive(&g_hookLock);
    }
    g_origExec(q, n, lists);
}

static bool InstallQueueHook(IDXGISwapChain* sc)
{
    ID3D12Device* d = nullptr;
    if (FAILED(sc->GetDevice(__uuidof(ID3D12Device), (void**)&d)) || !d) { Log("Swap chain is neither D3D11 nor D3D12"); return false; }
    D3D12_COMMAND_QUEUE_DESC qd = {}; qd.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    ID3D12CommandQueue* tmp = nullptr;
    if (FAILED(d->CreateCommandQueue(&qd, __uuidof(ID3D12CommandQueue), (void**)&tmp)) || !tmp) { d->Release(); Log("Temporary D3D12 queue failed"); return false; }
    void** slot = &(*(void***)tmp)[10];        // IUnknown 0-2, ID3D12Object 3-6, GetDevice 7, Update/CopyTileMappings 8-9, ExecuteCommandLists 10
    DWORD old = 0;
    bool ok = VirtualProtect(slot, sizeof(void*), PAGE_READWRITE, &old) != 0;
    if (ok)
    {
        if (*slot != (void*)HookExecuteCommandLists)
        {
            g_origExec = (FnExecLists)*slot;
            InterlockedExchangePointer(slot, (void*)HookExecuteCommandLists);
        }
        VirtualProtect(slot, sizeof(void*), old, &old);
        // the vtable now points into this module: it must never be unloaded (SHVDN reloads load a new copy instead)
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN, (LPCSTR)(void*)HookExecuteCommandLists, &self);
        g_hookDevice = d;                         // kept: identifies the game's queues
        Log("D3D12 swap chain: ExecuteCommandLists hooked to find the game's queue");
    }
    else { Log("VirtualProtect on the queue vtable failed (%lu)", GetLastError()); d->Release(); }
    tmp->Release();
    return ok;
}

// GTA V Enhanced: the swap chain was created on the game's D3D12 direct queue. We build a D3D11-on-12 device on that
// same queue, so the whole D3D11 renderer above is reused unchanged and our work is submitted in order before Present.
static bool InitDevice12(ID3D12CommandQueue* q)
{
    typedef HRESULT (WINAPI* Fn11On12)(IUnknown*, UINT, const D3D_FEATURE_LEVEL*, UINT, IUnknown* const*, UINT, UINT, ID3D11Device**, ID3D11DeviceContext**, D3D_FEATURE_LEVEL*);
    D3D12_COMMAND_QUEUE_DESC qd = q->GetDesc();
    if (qd.Type != D3D12_COMMAND_LIST_TYPE_DIRECT) { Log("D3D12 queue type %d is not DIRECT", (int)qd.Type); return false; }
    ID3D12Device* d12 = nullptr;
    if (FAILED(q->GetDevice(__uuidof(ID3D12Device), (void**)&d12)) || !d12) { Log("D3D12 queue without device"); return false; }
    AdapterNameFromLuid(d12->GetAdapterLuid());
    HMODULE d3d11 = LoadLibraryA("d3d11.dll");
    Fn11On12 create = d3d11 ? Proc<Fn11On12>(d3d11, "D3D11On12CreateDevice") : nullptr;
    if (!create) { d12->Release(); Log("D3D11On12CreateDevice not found"); return false; }
    IUnknown* queues[1] = { q };
    ID3D11Device* dev = nullptr; D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    HRESULT hr = create(d12, 0, nullptr, 0, queues, 1, 0, &dev, &G.ctx, &fl);
    d12->Release();
    if (FAILED(hr) || !dev) { Log("D3D11On12CreateDevice 0x%08lX", (unsigned long)hr); return false; }
    G.dev = dev;                                   // keeps the reference returned by the factory
    if (FAILED(dev->QueryInterface(__uuidof(ID3D11On12Device), (void**)&G.on12))) { Log("ID3D11On12Device unavailable"); return false; }
    G.queue = q; q->AddRef();
    G.api = 12;
    bool ok = CreateResources(dev);
    if (ok) Log("GPU ready (D3D12 via D3D11On12): level %X, capacity %d points, adapter %s", (unsigned)fl, G.capacity, g_gpuName);
    return ok;
}

// One frame on a D3D12 swap chain: wrap the current back buffer (PRESENT -> PRESENT), render, hand it back, flush.
static void RenderFrame12(IDXGISwapChain* sc)
{
    IDXGISwapChain3* sc3 = nullptr;
    if (FAILED(sc->QueryInterface(__uuidof(IDXGISwapChain3), (void**)&sc3)) || !sc3) { g_stats.errors++; return; }
    UINT idx = sc3->GetCurrentBackBufferIndex();
    ID3D12Resource* res = nullptr;
    HRESULT hr = sc3->GetBuffer(idx, __uuidof(ID3D12Resource), (void**)&res);
    sc3->Release();
    if (FAILED(hr) || !res) { g_stats.errors++; return; }
    D3D11_RESOURCE_FLAGS rf = {}; rf.BindFlags = D3D11_BIND_RENDER_TARGET;
    ID3D11Texture2D* bb = nullptr;
    hr = G.on12->CreateWrappedResource(res, &rf, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_PRESENT, __uuidof(ID3D11Texture2D), (void**)&bb);
    res->Release();
    if (FAILED(hr) || !bb) { if (g_stats.errors++ < 3) Log("CreateWrappedResource 0x%08lX", (unsigned long)hr); return; }
    ID3D11Resource* wr = bb;
    G.on12->AcquireWrappedResources(&wr, 1);
    RenderTo(bb);
    SafeRelease(G.rtv); G.bbPtr = nullptr;     // never keep a view on the game's back buffer past this frame
    G.ctx->ClearState();                       // unbind everything that references the wrapped buffer
    G.on12->ReleaseWrappedResources(&wr, 1);
    G.ctx->Flush();                            // submit to the game's queue now, ahead of its Present
    bb->Release();
}

static void OnPresent(void* swapChain)
{
    if (G.failed) return;
    if (g_shutdown)
    {
        if (G.dev) { ReleaseAll(); Log("Ressources GPU liberees"); }
        return;
    }
    IDXGISwapChain* sc = (IDXGISwapChain*)swapChain;
    if (!G.dev)
    {
        ID3D11Device* dev = nullptr;
        if (SUCCEEDED(sc->GetDevice(__uuidof(ID3D11Device), (void**)&dev)) && dev)
        {
            // GTA V Legacy (D3D11): unchanged path
            bool ok = InitDevice(dev);
            if (ok) { G.api = 11; IDXGIDevice* xd = nullptr; IDXGIAdapter* a = nullptr; if (SUCCEEDED(dev->QueryInterface(__uuidof(IDXGIDevice), (void**)&xd)) && SUCCEEDED(xd->GetAdapter(&a))) AdapterName(a); SafeRelease(a); SafeRelease(xd); }
            dev->Release();
            if (!ok) { G.failed = true; g_stats.state = -1; ReleaseAll(); return; }
        }
        else
        {
            // GTA V Enhanced (D3D12): find the game's direct queue first (hook), then build D3D11On12 on it
            if (!g_hookInstalled) { if (!InstallQueueHook(sc)) { G.failed = true; g_stats.state = -1; return; } g_hookInstalled = true; return; }
            ID3D12CommandQueue* q = g_gameQueue;
            if (!q) { if (++g_waitFrames == 600) Log("No D3D12 direct queue of the game seen after 600 frames"); return; }
            if (g_directQueues > 1) Log("%ld direct queues on the game's device: using the first one", (long)g_directQueues);
            bool ok = InitDevice12(q);
            if (!ok) { G.failed = true; g_stats.state = -1; ReleaseAll(); return; }
        }
        g_stats.state = 1;
    }
    if (G.api == 12) { RenderFrame12(sc); if (G.failed) { g_stats.state = -1; ReleaseAll(); } return; }
    ID3D11Texture2D* bb = nullptr;
    if (FAILED(sc->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&bb)) || !bb) { g_stats.errors++; return; }
    RenderTo(bb);
    bb->Release();
    if (G.failed) { g_stats.state = -1; ReleaseAll(); }
}

static void __attribute__((used)) PresentEntry(void* sc)
{
    // aucune exception C++ ne doit remonter dans le thread de rendu du jeu
    try { OnPresent(sc); } catch (...) { G.failed = true; g_stats.state = -1; }
}

// ------------------------------------------------------------------ API
static bool g_registered = false;

EXPORT int lc_version() { return 4; }

// Diagnostics: graphics API the game presents with (0 not yet known, 11 Legacy, 12 Enhanced) and adapter name.
EXPORT int lc_render_api() { return G.api; }
EXPORT const char* lc_gpu_name() { return g_gpuName; }
// D3D12 only: distinct direct queues seen on the game's device (1 expected), -1 if the queue hook is not installed.
EXPORT int lc_d3d12_queues() { return g_hookInstalled ? (int)g_directQueues : -1; }

// Offline benches: drive the present callback with a swap chain the bench created (D3D11 or D3D12).
EXPORT void lc_test_present(void* swapChain) { PresentEntry(swapChain); }

EXPORT int lc_init(const char* logPath, int capacity, int latency)
{
    if (logPath) snprintf(g_logPath, MAX_PATH, "%s", logPath);
    if (capacity >= 16384 && capacity <= 4194304 && !G.dev) G.capacity = capacity;
    if (!G.capacity) G.capacity = g_capacity;
    g_latency = latency < 0 ? 0 : (latency > 6 ? 6 : latency);
    InterlockedExchange(&g_shutdown, 0);
    HMODULE shv = GetModuleHandleA("ScriptHookV.dll");
    if (!shv) { Log("ScriptHookV.dll absent du processus"); return 0; }
    g_nInit = Proc<FnInit>(shv, "?nativeInit@@YAX_K@Z");
    g_nPush = Proc<FnPush>(shv, "?nativePush64@@YAX_K@Z");
    g_nCall = Proc<FnCall>(shv, "?nativeCall@@YAPEA_KXZ");
    if (!g_nInit || !g_nPush || !g_nCall) { Log("Invocateur ScriptHookV introuvable"); return 0; }
    if (!g_registered)
    {
        FnPresentReg reg = Proc<FnPresentReg>(shv, "?presentCallbackRegister@@YAXP6AXPEAX@Z@Z");
        if (!reg) { Log("presentCallbackRegister introuvable : pas de rendu GPU"); return 1; }
        reg(PresentEntry);
        g_registered = true;
        Log("Callback present enregistre (capacite %d, latence %d)", G.capacity, g_latency);
    }
    return 2;
}

// Arret : le callback reste enregistre (le desenregistrer pendant que le thread de rendu itere serait risque),
// il libere les ressources GPU a la prochaine image puis ne fait plus rien.
EXPORT void lc_shutdown() { InterlockedExchange(&g_renderOn, 0); InterlockedExchange(&g_shutdown, 1); }

EXPORT void lc_render_enable(int on) { InterlockedExchange(&g_renderOn, on ? 1 : 0); }

EXPORT void lc_points(const GPoint* p, int n)
{
    if (n <= 0) return;
    AcquireSRWLockExclusive(&g_lock);
    if (g_pending.size() < (size_t)G.capacity * 2) g_pending.insert(g_pending.end(), p, p + n);
    ReleaseSRWLockExclusive(&g_lock);
}

EXPORT void lc_clear() { AcquireSRWLockExclusive(&g_lock); g_pending.clear(); ReleaseSRWLockExclusive(&g_lock); InterlockedExchange(&g_clear, 1); }

EXPORT void lc_view(const View* v, int latency)
{
    AcquireSRWLockExclusive(&g_lock);
    g_views[g_viewCount % 8] = *v;
    g_viewCount++;
    if (g_viewCount >= 1 << 30) g_viewCount = 8 + (g_viewCount % 8);
    g_latency = latency < 0 ? 0 : (latency > 6 ? 6 : latency);
    ReleaseSRWLockExclusive(&g_lock);
}

EXPORT void lc_panel(int id, const uint32_t* rgba, int w, int h)
{
    if (id < 0 || id > 1 || w <= 0 || h <= 0 || w > 4096 || h > 2048) return;
    AcquireSRWLockExclusive(&g_lock);
    g_panelPix[id].assign(rgba, rgba + (size_t)w * h);
    g_panelW[id] = w; g_panelH[id] = h; g_panelDirty[id] = true;
    ReleaseSRWLockExclusive(&g_lock);
}

EXPORT void lc_capture(const char* path)
{
    if (!path) return;
    snprintf(g_capPath, MAX_PATH, "%s", path);
    InterlockedExchange(&g_capReq, 1);
}

EXPORT void lc_stats(RenderStats* s) { g_stats.capacity = G.capacity; *s = g_stats; }

EXPORT const char* lc_last_error() { return g_lastError; }

// ------------------------------------------------------------------ banc d'essai hors jeu
// Cree un peripherique (materiel, sinon WARP), une texture "ecran" BGRA, passe par EXACTEMENT le meme chemin que le jeu
// (etat isole, envoi en anneau, fenetre de remanence, dessin) puis relit les pixels.
EXPORT int lc_test_render(int w, int h, const GPoint* p, int n, const View* v, uint32_t* outPixels, int clearArgb)
{
    if (G.dev) return -10;
    if (!G.capacity) G.capacity = 65536;
    typedef HRESULT (WINAPI* FnCreate)(IDXGIAdapter*, D3D_DRIVER_TYPE, HMODULE, UINT, const D3D_FEATURE_LEVEL*, UINT, UINT, ID3D11Device**, D3D_FEATURE_LEVEL*, ID3D11DeviceContext**);
    HMODULE d3d = LoadLibraryA("d3d11.dll");
    FnCreate create = d3d ? Proc<FnCreate>(d3d, "D3D11CreateDevice") : nullptr;
    if (!create) return -1;
    ID3D11Device* dev = nullptr; ID3D11DeviceContext* ctx = nullptr; D3D_FEATURE_LEVEL fl;
    HRESULT hr = create(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev, &fl, &ctx);
    if (FAILED(hr)) hr = create(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev, &fl, &ctx);
    if (FAILED(hr)) return -2;
    SafeRelease(ctx);
    if (!InitDevice(dev)) { dev->Release(); ReleaseAll(); return -3; }
    dev->Release();
    D3D11_TEXTURE2D_DESC td = {};
    td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_RENDER_TARGET;
    ID3D11Texture2D* bb = nullptr;
    if (FAILED(G.dev->CreateTexture2D(&td, nullptr, &bb))) { ReleaseAll(); return -4; }
    // fond : simule l'image du jeu
    ID3D11RenderTargetView* tmp = nullptr;
    G.dev->CreateRenderTargetView(bb, nullptr, &tmp);
    float cc[4] = { ((clearArgb >> 16) & 255) / 255.f, ((clearArgb >> 8) & 255) / 255.f, (clearArgb & 255) / 255.f, 1.f };
    G.ctx->ClearRenderTargetView(tmp, cc);
    SafeRelease(tmp);
    // etat "du jeu" volontairement sale : doit etre intact apres notre rendu
    D3D11_VIEWPORT gameVp = { 7.f, 9.f, 33.f, 44.f, 0.f, 1.f };
    G.ctx->RSSetViewports(1, &gameVp);
    lc_points(p, n);
    lc_view(v, 0);
    InterlockedExchange(&g_renderOn, 1);
    RenderTo(bb);
    UINT nvp = 1; D3D11_VIEWPORT after = {};
    G.ctx->RSGetViewports(&nvp, &after);
    int stateKept = (nvp == 1 && after.TopLeftX == 7.f && after.Width == 33.f) ? 1 : 0;
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D* st = nullptr;
    if (FAILED(G.dev->CreateTexture2D(&td, nullptr, &st))) { bb->Release(); ReleaseAll(); return -5; }
    G.ctx->CopyResource(st, bb);
    D3D11_MAPPED_SUBRESOURCE m;
    if (SUCCEEDED(G.ctx->Map(st, 0, D3D11_MAP_READ, 0, &m)))
    {
        for (int y = 0; y < h; y++) memcpy(outPixels + (size_t)y * w, (const uint8_t*)m.pData + (size_t)y * m.RowPitch, (size_t)w * 4);
        G.ctx->Unmap(st, 0);
    }
    st->Release(); bb->Release();
    int live = g_stats.live;
    ReleaseAll();
    G.failed = false;
    AcquireSRWLockExclusive(&g_lock); g_viewCount = 0; g_pending.clear(); ReleaseSRWLockExclusive(&g_lock);
    return (stateKept ? 1000000 : 0) + live;
}

BOOL WINAPI DllMain(HINSTANCE, DWORD, LPVOID) { return TRUE; }

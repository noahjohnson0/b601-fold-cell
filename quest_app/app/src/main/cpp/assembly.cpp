// The assembly guide (see assembly.h for what it does and how it is driven).
//
// Frames: the CELL frame is the spec's (x forward from the arm bases toward the table's front edge,
// y left, z up, z = 0 on the breadboard tops), metres; everything in assembly.bin is in it. The
// STAGE frame is OpenXR's (y up). The registration is p_stage = R * p_cell + T.

#include <time.h>
#define XR_USE_TIMESPEC
#include "assembly.h"
#include <openxr/openxr_platform.h>

#include "asm_file.h"
#include "asm_math.h"

// The options menu (overlay.h + menu.h) is the guide's entry point when that code is in the tree;
// without it main.cpp draws the guide and left X + Y switches it on.
#if __has_include("overlay.h")
#define ASM_OVERLAY 1
#include "menu.h"
#include "overlay.h"
#else
#define ASM_OVERLAY 0
#endif

#include <android/imagedecoder.h>
#include <android/log.h>
#include <sys/stat.h>
#include <time.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#define ALOG(...) __android_log_print(ANDROID_LOG_INFO, "foldcell-asm", __VA_ARGS__)

namespace {

using namespace asmm;
using namespace asmf;

M3 from_xrq(const XrQuaternionf& q) { Q a; a.x = q.x; a.y = q.y; a.z = q.z; a.w = q.w; return from_quat(a); }
XrQuaternionf to_xrq(const M3& R) { Q a = to_quat(R); XrQuaternionf q; q.x = a.x; q.y = a.y; q.z = a.z; q.w = a.w; return q; }
Pose pose_of(const XrPosef& x) { Pose p; p.p = v3(x.position.x, x.position.y, x.position.z); p.q.x = x.orientation.x; p.q.y = x.orientation.y; p.q.z = x.orientation.z; p.q.w = x.orientation.w; return p; }

// sRGB display colour to linear (the swapchain is sRGB: shaders write linear values)
float lin1(float c) { return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f); }
V3 lin(V3 c) { return v3(lin1(c.x), lin1(c.y), lin1(c.z)); }

double now_ms() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}
double wall_s() {
    timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

// ---------------------------------------------------------------- the file's contents
struct Mesh {
    GLuint vbo = 0;
    GLsizei count = 0;
};
struct Image {
    size_t off = 0, len = 0;  // in the file buffer
    GLuint tex = 0;
    int w = 0, h = 0;
    double used = 0;
};


enum Mode { BROWSE, LIST, REGISTER };

struct State {
    bool loaded = false, active = false;
    std::string dir;
    AsmXr xr{};
    std::vector<uint8_t> file;
    time_t mtime = 0;
    double last_stat = 0;

    std::vector<Mesh> meshes;
    std::vector<Image> images;
    std::vector<Step> steps;
    std::vector<RegHole> reg;
    int list_img = -1, font_img = -1;
    std::vector<std::string> titles;
    std::vector<float> rows;  // 2 per step
    float grid_front = 0, pitch = 0.0254f;
    int grid_rows = 0, grid_holes = 0;

    // persisted
    int step = 0;
    bool registered = false;
    M3 R;
    V3 T;
    float h = 0.020f;  // m: pivot point above the board top when seated in a hole (est, adjustable)
    bool have_tip = false;
    V3 tip;
    float reg_rms_mm = -1;
    bool have_uuid = false;
    XrUuidEXT uuid{};
    std::vector<std::vector<uint8_t>> passed;  // per step, per touch-check

    // session
    Mode mode = BROWSE;
    int list_sel = 0;
    bool animate = true, picture = true, pinned = false;
    bool placed_default = false;
    V3 panel_p;
    M3 panel_R;
    std::vector<Pose> samples;
    bool trig_was = false;
    float stick_was[2] = {0, 0};
    bool btn_was[2][3] = {{false, false, false}, {false, false, false}};  // primary, secondary, click
    double chord_t = -1, rb_t = -1;
    bool chord_seen = false;
    int reg_i = 0;
    std::vector<V3> reg_meas;
    std::vector<int> reg_which;
    std::vector<float> reg_resid_mm;
    std::string status;
    double status_t = 0;
    double anim_t0 = 0;
    // anchors
    bool ext_entity = false, ext_storage = false, ext_query = false;
    XrSpace anchor = XR_NULL_HANDLE;
    XrAsyncRequestIdFB create_req = 0, save_req = 0, query_req = 0, status_req = 0;
    bool anchor_from_query = false;

    // GL
    GLuint prog_ghost = 0, prog_tex = 0, prog_flat = 0;
    GLint g_mvp, g_model, g_rgb, g_alpha, t_mvp, t_tex, t_alpha, t_uv, f_mvp, f_rgba;
    GLuint quad_vbo = 0, ring_vbo = 0, cone_vbo = 0, text_vbo = 0;
    GLsizei ring_n = 0, cone_n = 0;
};
State S;

const char* WANT[] = {"XR_FB_spatial_entity", "XR_FB_spatial_entity_storage", "XR_FB_spatial_entity_query"};

// ---------------------------------------------------------------- GL
GLuint compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        ALOG("shader: %s", log);
    }
    return s;
}
GLuint link(const char* vs, const char* fs) {
    GLuint p = glCreateProgram();
    glAttachShader(p, compile(GL_VERTEX_SHADER, vs));
    glAttachShader(p, compile(GL_FRAGMENT_SHADER, fs));
    glLinkProgram(p);
    return p;
}

// Output is premultiplied: the projection layer is composited over passthrough by its alpha.
const char* GHOST_VS = R"(#version 300 es
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 nrm;
uniform mat4 mvp;
uniform mat4 model;
out float v_l;
void main() {
    vec3 n = normalize(mat3(model) * nrm);
    v_l = 0.45 + 0.55 * abs(dot(n, normalize(vec3(0.3, 1.0, 0.5))));
    gl_Position = mvp * vec4(pos, 1.0);
})";
const char* GHOST_FS = R"(#version 300 es
precision mediump float;
in float v_l;
uniform vec3 rgb;
uniform float alpha;
out vec4 o;
void main() { o = vec4(rgb * v_l * alpha, alpha); })";
const char* TEX_VS = R"(#version 300 es
layout(location = 0) in vec3 pos;
layout(location = 1) in vec2 uv;
uniform mat4 mvp;
uniform vec4 uvr;  // u0 v0 u1 v1
out vec2 v_uv;
void main() { v_uv = mix(uvr.xy, uvr.zw, uv); gl_Position = mvp * vec4(pos, 1.0); })";
const char* TEX_FS = R"(#version 300 es
precision mediump float;
in vec2 v_uv;
uniform sampler2D tex;
uniform float alpha;
out vec4 o;
void main() { o = texture(tex, v_uv) * alpha; })";
const char* FLAT_VS = R"(#version 300 es
layout(location = 0) in vec3 pos;
uniform mat4 mvp;
void main() { gl_Position = mvp * vec4(pos, 1.0); })";
const char* FLAT_FS = R"(#version 300 es
precision mediump float;
uniform vec4 rgba;
out vec4 o;
void main() { o = vec4(rgba.rgb * rgba.a, rgba.a); })";

void init_gl() {
    S.prog_ghost = link(GHOST_VS, GHOST_FS);
    S.g_mvp = glGetUniformLocation(S.prog_ghost, "mvp");
    S.g_model = glGetUniformLocation(S.prog_ghost, "model");
    S.g_rgb = glGetUniformLocation(S.prog_ghost, "rgb");
    S.g_alpha = glGetUniformLocation(S.prog_ghost, "alpha");
    S.prog_tex = link(TEX_VS, TEX_FS);
    S.t_mvp = glGetUniformLocation(S.prog_tex, "mvp");
    S.t_tex = glGetUniformLocation(S.prog_tex, "tex");
    S.t_alpha = glGetUniformLocation(S.prog_tex, "alpha");
    S.t_uv = glGetUniformLocation(S.prog_tex, "uvr");
    S.prog_flat = link(FLAT_VS, FLAT_FS);
    S.f_mvp = glGetUniformLocation(S.prog_flat, "mvp");
    S.f_rgba = glGetUniformLocation(S.prog_flat, "rgba");

    // unit quad, x right y up, centred; 5 floats per vertex (pos, uv with v down the image)
    const float q[] = {-0.5f, -0.5f, 0, 0, 1, 0.5f, -0.5f, 0, 1, 1, 0.5f, 0.5f, 0, 1, 0,
                       -0.5f, -0.5f, 0, 0, 1, 0.5f, 0.5f, 0, 1, 0, -0.5f, 0.5f, 0, 0, 0};
    glGenBuffers(1, &S.quad_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, S.quad_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof q, q, GL_STATIC_DRAW);
    // hole marker: a flat ring in the cell's xy plane (radii m), and a downward cone (tip at z = 0)
    std::vector<float> r;
    const int K = 24;
    const float ri = 0.0045f, ro = 0.0075f;
    for (int k = 0; k < K; k++) {
        float a0 = 2 * M_PI * k / K, a1 = 2 * M_PI * (k + 1) / K;
        float p[4][3] = {{ri * cosf(a0), ri * sinf(a0), 0}, {ro * cosf(a0), ro * sinf(a0), 0},
                         {ro * cosf(a1), ro * sinf(a1), 0}, {ri * cosf(a1), ri * sinf(a1), 0}};
        int t[6] = {0, 1, 2, 0, 2, 3};
        for (int i : t) r.insert(r.end(), p[i], p[i] + 3);
    }
    S.ring_n = (GLsizei)(r.size() / 3);
    glGenBuffers(1, &S.ring_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, S.ring_vbo);
    glBufferData(GL_ARRAY_BUFFER, r.size() * 4, r.data(), GL_STATIC_DRAW);
    std::vector<float> c;
    const float cr = 0.006f, ch = 0.018f, sr = 0.0018f, sh = 0.03f;
    for (int k = 0; k < K; k++) {
        float a0 = 2 * M_PI * k / K, a1 = 2 * M_PI * (k + 1) / K;
        float tri[3][3] = {{0, 0, 0}, {cr * cosf(a0), cr * sinf(a0), ch}, {cr * cosf(a1), cr * sinf(a1), ch}};
        for (auto& v : tri) c.insert(c.end(), v, v + 3);
        float cap[3][3] = {{0, 0, ch}, {cr * cosf(a1), cr * sinf(a1), ch}, {cr * cosf(a0), cr * sinf(a0), ch}};
        for (auto& v : cap) c.insert(c.end(), v, v + 3);
        float sq[4][3] = {{sr * cosf(a0), sr * sinf(a0), ch}, {sr * cosf(a1), sr * sinf(a1), ch},
                          {sr * cosf(a1), sr * sinf(a1), ch + sh}, {sr * cosf(a0), sr * sinf(a0), ch + sh}};
        int t[6] = {0, 1, 2, 0, 2, 3};
        for (int i : t) c.insert(c.end(), sq[i], sq[i] + 3);
    }
    S.cone_n = (GLsizei)(c.size() / 3);
    glGenBuffers(1, &S.cone_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, S.cone_vbo);
    glBufferData(GL_ARRAY_BUFFER, c.size() * 4, c.data(), GL_STATIC_DRAW);
    glGenBuffers(1, &S.text_vbo);
}

// Decode on first use; keep at most 8 uploaded (a panel is 5.6 MB of texture).
GLuint texture(int i) {
    if (i < 0 || i >= (int)S.images.size()) return 0;
    Image& im = S.images[i];
    im.used = now_ms();
    if (im.tex) return im.tex;
    int live = 0, oldest = -1;
    for (int k = 0; k < (int)S.images.size(); k++)
        if (S.images[k].tex) {
            live++;
            if (oldest < 0 || S.images[k].used < S.images[oldest].used) oldest = k;
        }
    if (live >= 8 && oldest >= 0) {
        glDeleteTextures(1, &S.images[oldest].tex);
        S.images[oldest].tex = 0;
    }
    AImageDecoder* dec = nullptr;
    if (AImageDecoder_createFromBuffer(S.file.data() + im.off, im.len, &dec) != ANDROID_IMAGE_DECODER_SUCCESS) {
        ALOG("image %d: cannot decode", i);
        return 0;
    }
    AImageDecoder_setAndroidBitmapFormat(dec, ANDROID_BITMAP_FORMAT_RGBA_8888);  // premultiplied by default
    const AImageDecoderHeaderInfo* info = AImageDecoder_getHeaderInfo(dec);
    im.w = AImageDecoderHeaderInfo_getWidth(info);
    im.h = AImageDecoderHeaderInfo_getHeight(info);
    size_t stride = AImageDecoder_getMinimumStride(dec);
    std::vector<uint8_t> px(stride * im.h);
    int r = AImageDecoder_decodeImage(dec, px.data(), stride, px.size());
    AImageDecoder_delete(dec);
    if (r != ANDROID_IMAGE_DECODER_SUCCESS) return 0;
    glGenTextures(1, &im.tex);
    glBindTexture(GL_TEXTURE_2D, im.tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, (GLint)(stride / 4));
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, im.w, im.h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return im.tex;
}

// ---------------------------------------------------------------- loading

void free_file() {
    for (auto& m : S.meshes) glDeleteBuffers(1, &m.vbo);
    for (auto& im : S.images)
        if (im.tex) glDeleteTextures(1, &im.tex);
    S.meshes.clear();
    S.images.clear();
    S.steps.clear();
    S.reg.clear();
    S.rows.clear();
    S.loaded = false;
}

bool load_file() {
    std::string path = S.dir + "/assembly.bin";
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { ALOG("no %s", path.c_str()); return false; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> buf(n > 0 ? n : 0);
    bool rd = n > 0 && fread(buf.data(), 1, n, f) == (size_t)n;
    fclose(f);
    if (!rd) { ALOG("assembly.bin unreadable"); return false; }
    File fl;
    std::string err;
    if (!parse(buf.data(), buf.size(), fl, err)) { ALOG("assembly.bin: %s", err.c_str()); return false; }
    free_file();
    S.file.swap(buf);
    for (const MeshRef& mr : fl.meshes) {
        Mesh m;
        m.count = (GLsizei)mr.nv;
        glGenBuffers(1, &m.vbo);
        glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
        glBufferData(GL_ARRAY_BUFFER, (size_t)mr.nv * 24, S.file.data() + mr.off, GL_STATIC_DRAW);
        S.meshes.push_back(m);
    }
    for (const ImageRef& ir : fl.images) {
        Image im;
        im.off = ir.off;
        im.len = ir.len;
        S.images.push_back(im);
    }
    S.steps = fl.steps;
    S.reg = fl.reg;
    S.grid_front = fl.grid_front;
    S.pitch = fl.pitch;
    S.grid_rows = fl.grid_rows;
    S.grid_holes = fl.grid_holes;
    S.list_img = fl.list_img;
    S.rows = fl.rows;
    S.font_img = fl.font_img;
    S.titles = fl.titles;
    S.passed.resize(S.steps.size());
    for (size_t i = 0; i < S.steps.size(); i++) S.passed[i].resize(S.steps[i].checks.size(), 0);
    S.step = std::max(0, std::min(S.step, (int)S.steps.size() - 1));
    S.loaded = true;
    ALOG("assembly: %zu steps, %zu meshes, %zu images, %zu registration holes", S.steps.size(), S.meshes.size(),
         S.images.size(), S.reg.size());
    return true;
}

// ---------------------------------------------------------------- state and log
void say(const std::string& s) {
    S.status = s;
    S.status_t = now_ms();
    ALOG("%s", s.c_str());
}

void log_line(const std::string& json) {
    FILE* f = fopen((S.dir + "/assembly_log.txt").c_str(), "a");
    if (!f) return;
    fprintf(f, "{\"wall\":%.3f,%s}\n", wall_s(), json.c_str());
    fclose(f);
}

void save_state() {
    FILE* f = fopen((S.dir + "/assembly_state.txt.tmp").c_str(), "w");
    if (!f) return;
    fprintf(f, "active=%d\nstep=%d\nh=%.5f\n", S.active ? 1 : 0, S.step, S.h);
    if (S.registered) {
        fprintf(f, "R=");
        for (int i = 0; i < 9; i++) fprintf(f, "%.7f%s", S.R.m[i], i < 8 ? "," : "\n");
        fprintf(f, "T=%.6f,%.6f,%.6f\nrms_mm=%.3f\n", S.T.x, S.T.y, S.T.z, S.reg_rms_mm);
    }
    if (S.have_tip) fprintf(f, "tip=%.6f,%.6f,%.6f\n", S.tip.x, S.tip.y, S.tip.z);
    if (S.have_uuid) {
        fprintf(f, "uuid=");
        for (int i = 0; i < 16; i++) fprintf(f, "%02x", S.uuid.data[i]);
        fprintf(f, "\n");
    }
    for (size_t i = 0; i < S.passed.size(); i++)
        for (size_t j = 0; j < S.passed[i].size(); j++)
            if (S.passed[i][j]) fprintf(f, "passed=%zu,%zu\n", i, j);
    fclose(f);
    rename((S.dir + "/assembly_state.txt.tmp").c_str(), (S.dir + "/assembly_state.txt").c_str());
}

void load_state() {
    FILE* f = fopen((S.dir + "/assembly_state.txt").c_str(), "r");
    if (!f) return;
    char line[512];
    std::vector<std::pair<int, int>> passed;
    while (fgets(line, sizeof line, f)) {
        std::string s(line);
        while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
        size_t e = s.find('=');
        if (e == std::string::npos) continue;
        std::string k = s.substr(0, e), v = s.substr(e + 1);
        if (k == "active") S.active = atoi(v.c_str()) != 0;
        else if (k == "step") S.step = atoi(v.c_str());
        else if (k == "h") S.h = (float)atof(v.c_str());
        else if (k == "R") {
            if (sscanf(v.c_str(), "%f,%f,%f,%f,%f,%f,%f,%f,%f", &S.R.m[0], &S.R.m[1], &S.R.m[2], &S.R.m[3], &S.R.m[4],
                       &S.R.m[5], &S.R.m[6], &S.R.m[7], &S.R.m[8]) == 9)
                S.registered = true;
        } else if (k == "T") sscanf(v.c_str(), "%f,%f,%f", &S.T.x, &S.T.y, &S.T.z);
        else if (k == "rms_mm") S.reg_rms_mm = (float)atof(v.c_str());
        else if (k == "tip") S.have_tip = sscanf(v.c_str(), "%f,%f,%f", &S.tip.x, &S.tip.y, &S.tip.z) == 3;
        else if (k == "uuid" && v.size() == 32) {
            for (int i = 0; i < 16; i++) S.uuid.data[i] = (uint8_t)strtol(v.substr(i * 2, 2).c_str(), nullptr, 16);
            S.have_uuid = true;
        } else if (k == "passed") {
            int a, b;
            if (sscanf(v.c_str(), "%d,%d", &a, &b) == 2) passed.push_back({a, b});
        }
    }
    fclose(f);
    for (auto& p : passed)
        if (p.first < (int)S.passed.size() && p.second < (int)S.passed[p.first].size()) S.passed[p.first][p.second] = 1;
}

// ---------------------------------------------------------------- pivot and fit
// The controller's handle end seated in a hole and tilted about it: find the stage point P and the
// grip-frame offset o with R_i o + p_i = P for every sample (least squares, 6 unknowns).
Pivot tip_mean(const std::vector<Pose>& smp) {
    Pivot pv;
    pv.n = (int)smp.size();
    if (!S.have_tip || smp.empty()) return pv;
    V3 sum;
    std::vector<V3> pts;
    for (auto& s : smp) {
        V3 p = mul(from_quat(s.q), S.tip) + s.p;
        pts.push_back(p);
        sum = sum + p;
    }
    pv.P = sum * (1.f / pts.size());
    double ss = 0;
    for (auto& p : pts) ss += dot(p - pv.P, p - pv.P);
    pv.rms_mm = (float)sqrt(ss / pts.size()) * 1000;
    pv.o = S.tip;
    pv.ok = pv.rms_mm < 5;
    return pv;
}

Pivot capture(const std::vector<Pose>& smp) {
    Pivot pv = solve_pivot(smp);
    if (pv.ok) return pv;
    Pivot m = tip_mean(smp);
    if (m.ok) {
        m.spread_deg = pv.spread_deg;
        return m;
    }
    return pv;
}

// Rigid fit cell -> stage of matched points. Two points: yaw about stage up only (the boards are taken
// level); three or more: full rotation (Horn's quaternion method). Returns rms residual (m).
V3 to_cell(V3 p_stage) { return mulT(S.R, p_stage - S.T); }

// ---------------------------------------------------------------- anchors
template <typename F>
F xr_proc(const char* name) {
    PFN_xrVoidFunction f = nullptr;
    xrGetInstanceProcAddr(S.xr.instance, name, &f);
    return reinterpret_cast<F>(f);
}
bool anchors_ok() { return S.ext_entity && S.ext_storage && S.ext_query; }

void anchor_create() {
    if (!anchors_ok() || !S.registered) return;
    auto create = xr_proc<PFN_xrCreateSpatialAnchorFB>("xrCreateSpatialAnchorFB");
    if (!create) return;
    if (S.anchor != XR_NULL_HANDLE) {
        auto erase = xr_proc<PFN_xrEraseSpaceFB>("xrEraseSpaceFB");
        XrSpaceEraseInfoFB ei{XR_TYPE_SPACE_ERASE_INFO_FB};
        ei.space = S.anchor;
        ei.location = XR_SPACE_STORAGE_LOCATION_LOCAL_FB;
        XrAsyncRequestIdFB id;
        if (erase) erase(S.xr.session, &ei, &id);
        xrDestroySpace(S.anchor);
        S.anchor = XR_NULL_HANDLE;
    }
    XrSpatialAnchorCreateInfoFB ci{XR_TYPE_SPATIAL_ANCHOR_CREATE_INFO_FB};
    ci.space = S.xr.stage;
    ci.poseInSpace.orientation = to_xrq(S.R);
    ci.poseInSpace.position = {S.T.x, S.T.y, S.T.z};
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    auto conv = xr_proc<PFN_xrConvertTimespecTimeToTimeKHR>("xrConvertTimespecTimeToTimeKHR");
    XrTime t = 0;
    if (conv) conv(S.xr.instance, &ts, &t);
    ci.time = t;
    XrResult r = create(S.xr.session, &ci, &S.create_req);
    ALOG("anchor create: %d", (int)r);
}

void anchor_query() {
    if (!anchors_ok() || !S.have_uuid) return;
    auto query = xr_proc<PFN_xrQuerySpacesFB>("xrQuerySpacesFB");
    if (!query) return;
    XrSpaceUuidFilterInfoFB uf{XR_TYPE_SPACE_UUID_FILTER_INFO_FB};
    uf.uuidCount = 1;
    uf.uuids = &S.uuid;
    XrSpaceQueryInfoFB qi{XR_TYPE_SPACE_QUERY_INFO_FB};
    qi.queryAction = XR_SPACE_QUERY_ACTION_LOAD_FB;
    qi.maxResultCount = 4;
    qi.timeout = XR_INFINITE_DURATION;
    qi.filter = (const XrSpaceFilterInfoBaseHeaderFB*)&uf;
    XrResult r = query(S.xr.session, (XrSpaceQueryInfoBaseHeaderFB*)&qi, &S.query_req);
    ALOG("anchor query: %d", (int)r);
}

void anchor_enable(XrSpace sp, XrSpaceComponentTypeFB comp) {
    auto set = xr_proc<PFN_xrSetSpaceComponentStatusFB>("xrSetSpaceComponentStatusFB");
    if (!set) return;
    XrSpaceComponentStatusSetInfoFB si{XR_TYPE_SPACE_COMPONENT_STATUS_SET_INFO_FB};
    si.componentType = comp;
    si.enabled = XR_TRUE;
    si.timeout = 0;
    XrResult r = set(sp, &si, &S.status_req);
    ALOG("anchor component %d: %d", (int)comp, (int)r);
}

void anchor_save() {
    auto save = xr_proc<PFN_xrSaveSpaceFB>("xrSaveSpaceFB");
    if (!save || S.anchor == XR_NULL_HANDLE) return;
    XrSpaceSaveInfoFB si{XR_TYPE_SPACE_SAVE_INFO_FB};
    si.space = S.anchor;
    si.location = XR_SPACE_STORAGE_LOCATION_LOCAL_FB;
    si.persistenceMode = XR_SPACE_PERSISTENCE_MODE_INDEFINITE_FB;
    XrResult r = save(S.xr.session, &si, &S.save_req);
    ALOG("anchor save: %d", (int)r);
}

// ---------------------------------------------------------------- input
float get_f(XrAction a, int i) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = a;
    gi.subactionPath = S.xr.hand[i];
    XrActionStateFloat st{XR_TYPE_ACTION_STATE_FLOAT};
    return XR_SUCCEEDED(xrGetActionStateFloat(S.xr.session, &gi, &st)) && st.isActive ? st.currentState : 0.f;
}
bool get_b(XrAction a, int i) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = a;
    gi.subactionPath = S.xr.hand[i];
    XrActionStateBoolean st{XR_TYPE_ACTION_STATE_BOOLEAN};
    return XR_SUCCEEDED(xrGetActionStateBoolean(S.xr.session, &gi, &st)) && st.isActive && st.currentState;
}
void get_stick(int i, float* out) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = S.xr.stick;
    gi.subactionPath = S.xr.hand[i];
    XrActionStateVector2f st{XR_TYPE_ACTION_STATE_VECTOR2F};
    out[0] = out[1] = 0;
    if (XR_SUCCEEDED(xrGetActionStateVector2f(S.xr.session, &gi, &st)) && st.isActive) {
        out[0] = st.currentState.x;
        out[1] = st.currentState.y;
    }
}
bool locate(XrSpace sp, XrTime t, XrPosef& pose) {
    XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
    if (XR_FAILED(xrLocateSpace(sp, S.xr.stage, t, &loc))) return false;
    const XrSpaceLocationFlags need = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
    if ((loc.locationFlags & need) != need) return false;
    pose = loc.pose;
    return true;
}
void buzz(int hand, float amp, float ms) {
    XrHapticVibration v{XR_TYPE_HAPTIC_VIBRATION};
    v.amplitude = amp;
    v.duration = (XrDuration)(ms * 1e6);
    v.frequency = XR_FREQUENCY_UNSPECIFIED;
    XrHapticActionInfo hi{XR_TYPE_HAPTIC_ACTION_INFO};
    hi.action = S.xr.haptic;
    hi.subactionPath = S.xr.hand[hand];
    xrApplyHapticFeedback(S.xr.session, &hi, (const XrHapticBaseHeader*)&v);
}

void set_step(int k) {
    if (S.steps.empty()) return;
    k = std::max(0, std::min(k, (int)S.steps.size() - 1));
    if (k != S.step) {
        S.step = k;
        S.anim_t0 = now_ms();
        save_state();
#if ASM_OVERLAY
        menu::refresh();
#endif
        char b[64];
        snprintf(b, sizeof b, "\"event\":\"step\",\"step\":%d", k + 1);
        log_line(b);
    }
}

// The pivot point's height above the board top: the cell moves down by as much as h goes up.
void nudge_h(float dh) {
    const float h0 = S.h;
    S.h = std::max(0.f, std::min(0.06f, S.h + dh));
    if (S.registered) S.T = S.T - mul(S.R, v3(0, 0, S.h - h0));
}

void start_register() {
    S.mode = REGISTER;
    S.anchor_from_query = false;  // the new fit is drawn, not the old anchor
    S.reg_i = 0;
    S.reg_meas.clear();
    S.reg_which.clear();
    S.reg_resid_mm.clear();
    say("Register: seat the right controller in hole A");
}

// cell position (board top) of the nearest grid hole to a cell point, with its count
V3 nearest_grid_hole(V3 c, int& row, int& hole) {
    row = (int)lroundf((S.grid_front - c.x) / S.pitch);
    hole = (int)lroundf(fabsf(c.y) / S.pitch);
    row = std::max(1, std::min(row, S.grid_rows));
    hole = std::max(1, std::min(hole, S.grid_holes));
    return v3(S.grid_front - row * S.pitch, (c.y >= 0 ? 1 : -1) * hole * S.pitch, 0);
}

void finish_capture(const Pivot& pv) {
    char b[512];
    snprintf(b, sizeof b,
             "\"event\":\"capture\",\"mode\":\"%s\",\"step\":%d,\"n\":%d,\"spread_deg\":%.1f,\"rms_mm\":%.2f,"
             "\"ok\":%d,\"P\":[%.5f,%.5f,%.5f],\"o\":[%.5f,%.5f,%.5f],\"h\":%.4f",
             S.mode == REGISTER ? "register" : "check", S.step + 1, pv.n, pv.spread_deg, pv.rms_mm, pv.ok ? 1 : 0,
             pv.P.x, pv.P.y, pv.P.z, pv.o.x, pv.o.y, pv.o.z, S.h);
    log_line(b);
    if (!pv.ok) {
        snprintf(b, sizeof b, "Capture failed (%d samples, tilt %.0f deg, rms %.1f mm): tilt more, hold still in the hole",
                 pv.n, pv.spread_deg, pv.rms_mm);
        say(b);
        buzz(1, 0.8f, 200);
        return;
    }
    if (S.mode == REGISTER) {
        if (pv.spread_deg >= 15) {  // a full pivot: refine the tip offset (running mean over captures)
            S.tip = S.have_tip ? (S.tip * 0.5f + pv.o * 0.5f) : pv.o;
            S.have_tip = true;
        }
        S.reg_meas.push_back(pv.P);
        S.reg_which.push_back(S.reg_i);
        S.reg_i++;
        buzz(1, 0.4f, 60);
        if (S.reg_meas.size() >= 2) {
            std::vector<V3> c;
            for (int w : S.reg_which) c.push_back(S.reg[w].p + v3(0, 0, S.h));
            M3 R;
            V3 T;
            float rms = fit(c, S.reg_meas, R, T, S.reg_resid_mm);
            S.R = R;
            S.T = T;
            S.registered = true;
            S.reg_rms_mm = rms * 1000;
            std::string per;
            for (size_t i = 0; i < S.reg_resid_mm.size(); i++) {
                snprintf(b, sizeof b, "%s%.2f", i ? "," : "", S.reg_resid_mm[i]);
                per += b;
            }
            snprintf(b, sizeof b, "\"event\":\"register\",\"n\":%zu,\"rms_mm\":%.3f,\"resid_mm\":[%s],\"h\":%.4f",
                     S.reg_meas.size(), S.reg_rms_mm, per.c_str(), S.h);
            log_line(b);
        }
        if (S.reg_i < (int)S.reg.size()) {
            snprintf(b, sizeof b, "Hole %c done (pivot %.1f mm, tilt %.0f deg). Now hole %c%s", 'A' + S.reg_i - 1,
                     pv.rms_mm, pv.spread_deg, 'A' + S.reg_i, S.reg_meas.size() >= 3 ? "  or A: done" : "");
        } else {
            snprintf(b, sizeof b, "Registered on %zu holes: %.1f mm rms. A: keep  B: redo", S.reg_meas.size(), S.reg_rms_mm);
        }
        say(b);
        return;
    }
    if (!S.registered) {
        say("Register first (right B held 1.5 s)");
        return;
    }
    // touch-check against this step's targets, else a probe of the nearest board hole
    V3 c = to_cell(pv.P);
    Step& st = S.steps[S.step];
    int best = -1;
    float bd = 1e9f;
    for (size_t i = 0; i < st.checks.size(); i++) {
        float d = hypotf(c.x - st.checks[i].p.x, c.y - st.checks[i].p.y);
        if (d < bd) bd = d, best = (int)i;
    }
    if (best >= 0 && bd < 0.03f) {
        const Check& k = st.checks[best];
        const bool pass = bd <= k.tol;
        if (pass) S.passed[S.step][best] = 1;
        save_state();
        // direction in words, in the cell frame (x forward = toward the table's front edge, y left)
        float dx = (c.x - k.p.x) * 1000, dy = (c.y - k.p.y) * 1000;
        snprintf(b, sizeof b, "Touch-check %d: %.1f mm %s (%.1f mm %s, %.1f mm %s), limit %.0f mm", best + 1, bd * 1000,
                 pass ? "OK" : "OFF", fabsf(dx), dx >= 0 ? "front" : "back", fabsf(dy), dy >= 0 ? "left" : "right",
                 pass ? "" : "", k.tol * 1000);
        say(b);
        buzz(1, pass ? 0.3f : 0.9f, pass ? 50 : 300);
        snprintf(b, sizeof b, "\"event\":\"touch_check\",\"step\":%d,\"check\":%d,\"err_mm\":%.2f,\"dx_mm\":%.2f,"
                 "\"dy_mm\":%.2f,\"dz_mm\":%.2f,\"pass\":%d,\"tol_mm\":%.1f", S.step + 1, best + 1, bd * 1000, dx, dy,
                 (c.z - k.p.z) * 1000, pass ? 1 : 0, k.tol * 1000);
        log_line(b);
        return;
    }
    int row, hole;
    V3 g = nearest_grid_hole(c, row, hole);
    V3 e = (c - v3(0, 0, S.h)) - g;
    snprintf(b, sizeof b, "Probe: %s board row %d hole %d: %.1f mm off (x %+.1f y %+.1f z %+.1f)",
             c.y >= 0 ? "left" : "right", row, hole, hypotf(e.x, e.y) * 1000, e.x * 1000, e.y * 1000, e.z * 1000);
    say(b);
    buzz(1, 0.3f, 40);
    snprintf(b, sizeof b, "\"event\":\"probe\",\"board\":\"%s\",\"row\":%d,\"hole\":%d,\"err_xy_mm\":%.2f,"
             "\"e_mm\":[%.2f,%.2f,%.2f],\"reg_rms_mm\":%.2f", c.y >= 0 ? "left" : "right", row, hole,
             hypotf(e.x, e.y) * 1000, e.x * 1000, e.y * 1000, e.z * 1000, S.reg_rms_mm);
    log_line(b);
}

void place_default(XrTime t) {  // unregistered: the cell in front of the head, as a preview
    XrPosef head;
    if (!locate(S.xr.view, t, head)) return;
    M3 Rh = from_xrq(head.orientation);
    V3 fwd = mul(Rh, v3(0, 0, -1));
    float yaw = atan2f(-fwd.x, -fwd.z);  // stage heading of the gaze
    // cell x points back at the operator (they stand at the table's front edge)
    S.R = mmul(rot_y(yaw + (float)M_PI), cell_axes());
    V3 h = v3(head.position.x, head.position.y, head.position.z);
    V3 f = unit(v3(fwd.x, 0, fwd.z));
    S.T = h + f * 0.85f + v3(0, -0.55f, 0);
    S.placed_default = true;
}

}  // namespace

// ---------------------------------------------------------------- API
const char* const* asm_wanted_extensions(int* n) {
    *n = 3;
    return WANT;
}

void asm_extension_enabled(const char* name) {
    if (!strcmp(name, WANT[0])) S.ext_entity = true;
    if (!strcmp(name, WANT[1])) S.ext_storage = true;
    if (!strcmp(name, WANT[2])) S.ext_query = true;
}

void asm_init(const char* files_dir, const AsmXr& xr) {
    S.xr = xr;
    S.dir = files_dir ? files_dir : "";
    init_gl();
    load_state();
    struct stat st;
    if (stat((S.dir + "/assembly.bin").c_str(), &st) == 0) S.mtime = st.st_mtime;
    if (load_file()) load_state();  // passed checks need the step sizes
    if (S.registered && S.have_uuid) anchor_query();
    ALOG("assembly guide: %s, %s, anchors %s", S.loaded ? "loaded" : "no file", S.registered ? "registered" : "unregistered",
         anchors_ok() ? "available" : "unavailable");
}

bool asm_active() { return S.active && S.loaded; }

void asm_toggle() {
    S.active = !S.active;
    save_state();
    ALOG("guide %s", S.active ? "on" : "off");
}

void asm_update(XrTime t) {
    if (now_ms() - S.last_stat > 2000) {  // a newly pushed assembly.bin
        S.last_stat = now_ms();
        struct stat st;
        if (stat((S.dir + "/assembly.bin").c_str(), &st) == 0 && st.st_mtime != S.mtime) {
            S.mtime = st.st_mtime;
            if (load_file()) {
                load_state();
                say("New assembly.bin loaded");
            }
        }
    }
    // the on/off chord works even when the guide is off
    const bool lx = get_b(S.xr.primary, 0), ly = get_b(S.xr.secondary, 0);
    if (lx && ly) {
        if (S.chord_t < 0) S.chord_t = now_ms();
        else if (now_ms() - S.chord_t > 1000) {
            asm_toggle();
            buzz(0, 0.5f, 80);
            S.chord_t = 1e18;  // once per hold
        }
    } else {
        S.chord_t = -1;
    }
    if (!asm_active()) {
        S.btn_was[0][0] = lx;
        S.btn_was[0][1] = ly;
        if (lx && ly) S.chord_seen = true;
        return;
    }
    if (S.anchor != XR_NULL_HANDLE && S.anchor_from_query) {  // the saved anchor wins over the stage copy
        XrPosef a;
        if (locate(S.anchor, t, a)) {
            S.R = from_xrq(a.orientation);
            S.T = v3(a.position.x, a.position.y, a.position.z);
        }
    }
    if (!S.registered && !S.placed_default) place_default(t);

    bool btn[2][3];
    for (int i = 0; i < 2; i++) {
        btn[i][0] = get_b(S.xr.primary, i);
        btn[i][1] = get_b(S.xr.secondary, i);
        btn[i][2] = get_b(S.xr.stick_click, i);
    }
#if ASM_OVERLAY
    if (menu::is_open()) {  // the menu owns the controllers: remember the buttons, act on nothing
        for (int i = 0; i < 2; i++)
            for (int b = 0; b < 3; b++) S.btn_was[i][b] = btn[i][b];
        get_stick(1, S.stick_was);
        S.trig_was = false;
        S.samples.clear();
        S.rb_t = -1;
        return;
    }
#endif
    auto pressed = [&](int hand, int b) { return btn[hand][b] && !S.btn_was[hand][b]; };
    float rs[2];
    get_stick(1, rs);
    const bool flick_up = rs[1] > 0.7f && S.stick_was[1] <= 0.7f, flick_dn = rs[1] < -0.7f && S.stick_was[1] >= -0.7f;
    const bool flick_l = rs[0] < -0.7f && S.stick_was[0] >= -0.7f, flick_r = rs[0] > 0.7f && S.stick_was[0] <= 0.7f;
    const bool chord = lx && ly;

    // right B: a tap (released within 0.5 s) is "back"; held 1.5 s it starts a registration
    bool b_tap = false;
    if (btn[1][1]) {
        if (S.rb_t < 0) S.rb_t = now_ms();
        else if (S.rb_t < 1e17 && now_ms() - S.rb_t > 1500) {
            start_register();
            buzz(1, 0.5f, 80);
            S.rb_t = 1e18;  // once per hold, and no tap on release
        }
    } else {
        if (S.rb_t >= 0 && S.rb_t < 1e17 && now_ms() - S.rb_t < 500) b_tap = true;
        S.rb_t = -1;
    }

    // left X / Y act on release, and not after a chord (X + Y is the on/off switch)
    if (chord) S.chord_seen = true;
    if (!btn[0][0] && S.btn_was[0][0] && !S.chord_seen) S.picture = !S.picture;
    if (!btn[0][1] && S.btn_was[0][1] && !S.chord_seen) S.pinned = !S.pinned;
    if (!btn[0][0] && !btn[0][1]) S.chord_seen = false;
    if (S.mode == REGISTER) {
        if (fabsf(rs[1]) > 0.5f) nudge_h((rs[1] > 0 ? 1 : -1) * 0.0002f);  // board edges against the real ones
        if (pressed(1, 0) && S.reg_meas.size() >= 2) {  // A: keep
            S.mode = BROWSE;
            save_state();
            anchor_create();
            char b[160];
            snprintf(b, sizeof b, "Registration kept: %.1f mm rms on %zu holes, pivot height %.0f mm", S.reg_rms_mm,
                     S.reg_meas.size(), S.h * 1000);
            say(b);
            snprintf(b, sizeof b, "\"event\":\"register_keep\",\"n\":%zu,\"rms_mm\":%.3f,\"h\":%.4f", S.reg_meas.size(),
                     S.reg_rms_mm, S.h);
            log_line(b);
        } else if (b_tap) {  // B tap: redo the last hole
            if (!S.reg_meas.empty()) {
                S.reg_meas.pop_back();
                S.reg_which.pop_back();
                S.reg_i = S.reg_which.empty() ? 0 : S.reg_which.back() + 1;
                say("Redo that hole");
            } else {
                S.mode = BROWSE;
                say("Registration cancelled");
            }
        }
    } else if (S.mode == LIST) {
        if (flick_up) S.list_sel = std::max(0, S.list_sel - 1);
        if (flick_dn) S.list_sel = std::min((int)S.steps.size() - 1, S.list_sel + 1);
        if (pressed(1, 0)) {
            set_step(S.list_sel);
            S.mode = BROWSE;
        }
        if (b_tap) S.mode = BROWSE;
    } else {
        if (pressed(1, 0) || flick_r) set_step(S.step + 1);
        if (b_tap || flick_l) set_step(S.step - 1);
        if (flick_up || flick_dn) {
            S.mode = LIST;
            S.list_sel = S.step;
        }
        if (pressed(1, 2)) S.animate = !S.animate;
    }

    // trigger held: collect grip poses for a pivot (registration, touch-check or probe)
    const bool trig = get_f(S.xr.trigger, 1) > 0.6f;
    XrPosef grip;
    const bool have_grip = locate(S.xr.grip_space[1], t, grip);
    if (trig && have_grip && (S.mode == REGISTER ? S.reg_i < (int)S.reg.size() : true)) {
        if (!S.trig_was) S.samples.clear();
        S.samples.push_back(pose_of(grip));
    }
    if (!trig && S.trig_was && S.samples.size() >= 15) {  // a quarter second at least: a tap is not a capture
        finish_capture(capture(S.samples));
        S.samples.clear();
    }
    S.trig_was = trig;

    // the panel: above the left hand, facing the head, unless pinned
    XrPosef lh, head;
    if (!S.pinned && locate(S.xr.grip_space[0], t, lh) && locate(S.xr.view, t, head)) {
        V3 p = v3(lh.position.x, lh.position.y, lh.position.z) + v3(0, 0.20f, 0);
        V3 hp = v3(head.position.x, head.position.y, head.position.z);
        V3 zf = unit(hp - p);  // panel normal toward the eyes
        V3 xr = unit(cross(v3(0, 1, 0), zf));
        V3 yu = cross(zf, xr);
        M3 R;
        const float m[9] = {xr.x, yu.x, zf.x, xr.y, yu.y, zf.y, xr.z, yu.z, zf.z};
        memcpy(R.m, m, sizeof m);
        S.panel_p = p;
        S.panel_R = R;
    }
    for (int i = 0; i < 2; i++)
        for (int b = 0; b < 3; b++) S.btn_was[i][b] = btn[i][b];
    S.stick_was[0] = rs[0];
    S.stick_was[1] = rs[1];
}

void asm_on_event(const XrEventDataBuffer& ev) {
    if (ev.type == XR_TYPE_EVENT_DATA_SPATIAL_ANCHOR_CREATE_COMPLETE_FB) {
        auto* e = (const XrEventDataSpatialAnchorCreateCompleteFB*)&ev;
        if (e->requestId != S.create_req) return;
        ALOG("anchor created: %d", (int)e->result);
        if (XR_FAILED(e->result)) return;
        S.anchor = e->space;
        S.anchor_from_query = false;  // made from the registration just kept: same pose
        S.uuid = e->uuid;
        anchor_enable(S.anchor, XR_SPACE_COMPONENT_TYPE_STORABLE_FB);
    } else if (ev.type == XR_TYPE_EVENT_DATA_SPACE_SET_STATUS_COMPLETE_FB) {
        auto* e = (const XrEventDataSpaceSetStatusCompleteFB*)&ev;
        ALOG("anchor component status: %d (component %d)", (int)e->result, (int)e->componentType);
        if (e->space == S.anchor && e->componentType == XR_SPACE_COMPONENT_TYPE_STORABLE_FB && !S.anchor_from_query)
            anchor_save();
        if (e->space == S.anchor && e->componentType == XR_SPACE_COMPONENT_TYPE_LOCATABLE_FB) S.anchor_from_query = true;
    } else if (ev.type == XR_TYPE_EVENT_DATA_SPACE_SAVE_COMPLETE_FB) {
        auto* e = (const XrEventDataSpaceSaveCompleteFB*)&ev;
        if (e->requestId != S.save_req) return;
        ALOG("anchor saved: %d", (int)e->result);
        if (XR_SUCCEEDED(e->result)) {
            S.have_uuid = true;
            save_state();
            log_line("\"event\":\"anchor_saved\"");
            say("Saved as a spatial anchor: survives restarts");
        }
    } else if (ev.type == XR_TYPE_EVENT_DATA_SPACE_QUERY_RESULTS_AVAILABLE_FB) {
        auto* e = (const XrEventDataSpaceQueryResultsAvailableFB*)&ev;
        if (e->requestId != S.query_req) return;
        auto retrieve = xr_proc<PFN_xrRetrieveSpaceQueryResultsFB>("xrRetrieveSpaceQueryResultsFB");
        if (!retrieve) return;
        XrSpaceQueryResultsFB res{XR_TYPE_SPACE_QUERY_RESULTS_FB};
        XrSpaceQueryResultFB out[4];
        res.resultCapacityInput = 4;
        res.results = out;
        if (XR_FAILED(retrieve(S.xr.session, S.query_req, &res))) return;
        for (uint32_t i = 0; i < res.resultCountOutput; i++)
            if (!memcmp(out[i].uuid.data, S.uuid.data, 16)) {
                S.anchor = out[i].space;
                anchor_enable(S.anchor, XR_SPACE_COMPONENT_TYPE_LOCATABLE_FB);
                S.anchor_from_query = true;  // ALREADY_SET is the common answer; locating works either way
                log_line("\"event\":\"anchor_loaded\"");
                say("Registration restored from the spatial anchor");
            }
    }
}

namespace {
void draw_guide(const float* PV, const float* eye) {
    if (!asm_active()) return;
    (void)eye;
    const double tms = now_ms();
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    for (int a = 2; a < 8; a++) glDisableVertexAttribArray(a);
    float C[16], M[16], MVP[16];
    mat4(C, S.R, S.T);  // cell -> stage

    // explode/insert animation: 1.2 s from the picture's place to the final one, then 1 s still
    const double ph = fmod((tms - S.anim_t0) / 1000.0, 2.2);
    const float k = S.animate ? (float)(ph < 1.2 ? 1.0 - 0.5 * (1 - cos(M_PI * ph / 1.2)) : 0.0) : 0.f;
    const Step& cur = S.steps[S.step];

    auto draw_inst = [&](const Inst& in, float kx, V3 rgb, float alpha) {
        const Mesh& m = S.meshes[in.mesh];
        V3 off = in.at + in.explode * kx;
        float Tm[16];
        M3 I;
        mat4(Tm, I, off);
        mat4_mul(M, C, Tm);
        mat4_mul(MVP, PV, M);
        glUniformMatrix4fv(S.g_mvp, 1, GL_FALSE, MVP);
        glUniformMatrix4fv(S.g_model, 1, GL_FALSE, M);
        glUniform3f(S.g_rgb, rgb.x, rgb.y, rgb.z);
        glUniform1f(S.g_alpha, alpha);
        glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, (const void*)0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, (const void*)12);
        glDrawArrays(GL_TRIANGLES, 0, m.count);
    };

    glUseProgram(S.prog_ghost);
    // this step's new parts: their own colours, solid enough to read against the real table
    glDepthMask(GL_TRUE);
    const float pulse = 0.55f + 0.12f * sinf((float)(tms / 1000.0 * 2 * M_PI * 0.7));
    for (const Inst& in : cur.insts)
        if (in.role == 0) draw_inst(in, k, in.rgb, pulse);
        else if (in.role == 2) draw_inst(in, 0, in.rgb, 0.9f);
    // parts already in place that this step works on: amber
    for (const Inst& in : cur.insts)
        if (in.role == 1) draw_inst(in, 0, lin(v3(1.0f, 0.75f, 0.25f)), 0.30f);
    // done parts, faint; upcoming parts are not drawn. Unregistered, the boards always show (a preview).
    glDepthMask(GL_FALSE);
    for (int s = 0; s < S.step; s++)
        for (const Inst& in : S.steps[s].insts)
            if (in.role == 0) draw_inst(in, 0, lin(v3(0.85f, 0.88f, 0.9f)), 0.10f);
    if (S.mode == REGISTER || !S.registered)  // the board hole grid, to judge the fit against the real holes
        for (const Step& s : S.steps)
            for (const Inst& in : s.insts)
                if (in.role == 2) draw_inst(in, 0, in.rgb, 0.9f);

    // fastener holes: a ring at the hole and an arrow bobbing down into it; touch-check holes cyan
    glUseProgram(S.prog_flat);
    glDisable(GL_DEPTH_TEST);
    const float bob = 0.006f * (0.5f + 0.5f * sinf((float)(tms / 1000.0 * 2 * M_PI * 1.2)));
    auto marker = [&](V3 p, V3 rgb, float alpha, bool arrow) {
        float Tm[16];
        M3 I;
        mat4(Tm, I, p + v3(0, 0, 0.0008f));
        mat4_mul(M, C, Tm);
        mat4_mul(MVP, PV, M);
        glUniformMatrix4fv(S.f_mvp, 1, GL_FALSE, MVP);
        const V3 c = lin(rgb);
        glUniform4f(S.f_rgba, c.x, c.y, c.z, alpha);
        glBindBuffer(GL_ARRAY_BUFFER, S.ring_vbo);
        glEnableVertexAttribArray(0);
        glDisableVertexAttribArray(1);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, (const void*)0);
        glDrawArrays(GL_TRIANGLES, 0, S.ring_n);
        if (!arrow) return;
        mat4(Tm, I, p + v3(0, 0, 0.004f + bob));
        mat4_mul(M, C, Tm);
        mat4_mul(MVP, PV, M);
        glUniformMatrix4fv(S.f_mvp, 1, GL_FALSE, MVP);
        glBindBuffer(GL_ARRAY_BUFFER, S.cone_vbo);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, (const void*)0);
        glDrawArrays(GL_TRIANGLES, 0, S.cone_n);
    };
    if (S.mode == REGISTER) {
        for (size_t i = 0; i < S.reg.size(); i++) {
            const bool done = std::find(S.reg_which.begin(), S.reg_which.end(), (int)i) != S.reg_which.end();
            const bool next = (int)i == S.reg_i;
            marker(S.reg[i].p, done ? v3(0.3f, 0.9f, 0.4f) : next ? v3(0.3f, 0.8f, 1.0f) : v3(0.7f, 0.7f, 0.7f),
                   next ? 0.95f : 0.6f, next && S.registered);
        }
    } else {
        for (const Hole& h : cur.holes)
            marker(h.p, h.flags & 1 ? v3(1.0f, 0.4f, 0.9f) : v3(1.0f, 0.85f, 0.2f), 0.9f, true);
        for (size_t i = 0; i < cur.checks.size(); i++)
            marker(cur.checks[i].p, S.passed[S.step][i] ? v3(0.3f, 0.95f, 0.4f) : v3(0.3f, 0.85f, 1.0f), 0.95f, false);
    }

    // panels near the left hand
    glUseProgram(S.prog_tex);
    glActiveTexture(GL_TEXTURE0);
    glUniform1i(S.t_tex, 0);
    glUniform4f(S.t_uv, 0, 0, 1, 1);
    auto quad = [&](int img, V3 center, float w, float alpha) -> float {  // returns the height drawn
        GLuint tex = texture(img);
        if (!tex) return 0;
        const Image& im = S.images[img];
        const float h = w * im.h / (float)im.w;
        float P[16], Sc[16], Mq[16];
        mat4(P, S.panel_R, center);
        M3 D;
        D.m[0] = w;
        D.m[4] = h;
        mat4(Sc, D, v3(0, 0, 0));
        mat4_mul(Mq, P, Sc);
        mat4_mul(MVP, PV, Mq);
        glUniformMatrix4fv(S.t_mvp, 1, GL_FALSE, MVP);
        glUniform1f(S.t_alpha, alpha);
        glBindTexture(GL_TEXTURE_2D, tex);
        glBindBuffer(GL_ARRAY_BUFFER, S.quad_vbo);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 20, (const void*)0);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 20, (const void*)12);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        return h;
    };
    auto along = [&](float dx, float dy) { return S.panel_p + mul(S.panel_R, v3(dx, dy, 0)); };
    const float PW = 0.34f;
    float panel_h = 0;
    if (S.mode == REGISTER) {
        const int i = std::min(S.reg_i, (int)S.reg.size() - 1);
        if (S.reg_i < (int)S.reg.size()) panel_h = quad(S.reg[i].label, along(0, 0), PW, 1);
    } else if (S.mode == LIST) {
        panel_h = quad(S.list_img, along(0, 0), PW, 1);
        if (panel_h > 0 && S.list_sel * 2 + 1 < (int)S.rows.size()) {  // highlight the selected row
            glUseProgram(S.prog_flat);
            const float y0 = S.rows[S.list_sel * 2], y1 = S.rows[S.list_sel * 2 + 1];
            const float cy = panel_h * (0.5f - (y0 + y1) / 2);
            float P[16], Sc[16], Mq[16];
            mat4(P, S.panel_R, along(0, cy) + mul(S.panel_R, v3(0, 0, 0.001f)));
            M3 D;
            D.m[0] = PW * 0.96f;
            D.m[4] = panel_h * (y1 - y0);
            mat4(Sc, D, v3(0, 0, 0));
            mat4_mul(Mq, P, Sc);
            mat4_mul(MVP, PV, Mq);
            glUniformMatrix4fv(S.f_mvp, 1, GL_FALSE, MVP);
            glUniform4f(S.f_rgba, lin1(0.4f), lin1(0.75f), 1.0f, 0.25f);
            glBindBuffer(GL_ARRAY_BUFFER, S.quad_vbo);
            glEnableVertexAttribArray(0);
            glDisableVertexAttribArray(1);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 20, (const void*)0);
            glDrawArrays(GL_TRIANGLES, 0, 6);
            glUseProgram(S.prog_tex);
        }
    } else {
        panel_h = quad(cur.panel, along(0, 0), PW, 1);
        if (S.picture && cur.picture >= 0 && cur.picture < (int)S.images.size()) {
            const Image& im = S.images[cur.picture];
            const float pw = 0.24f, phh = im.w ? pw * im.h / im.w : 0.15f;
            quad(cur.picture, along(0, panel_h / 2 + phh / 2 + 0.01f), pw, 1);
        }
        // the touch-check label of the next check not yet passed, below the panel
        for (size_t i = 0; i < cur.checks.size(); i++)
            if (!S.passed[S.step][i] && cur.checks[i].label >= 0) {
                const Image& im = S.images[cur.checks[i].label];
                const float lw = 0.24f, lh = im.w ? lw * im.h / im.w : 0.05f;
                quad(cur.checks[i].label, along(0, -panel_h / 2 - lh / 2 - 0.035f), lw, 1);
                break;
            }
    }

    // the status line (runtime text, from the font atlas) under the panel
    std::string line = S.status;
    if (tms - S.status_t > 15000 || line.empty()) {
        char b[160];
        if (!S.registered) snprintf(b, sizeof b, "NOT REGISTERED: preview only. Hold right B 1.5 s to register.");
        else snprintf(b, sizeof b, "step %d/%zu   registration %.1f mm rms   pivot height %.0f mm%s", S.step + 1,
                      S.steps.size(), S.reg_rms_mm, S.h * 1000, S.anchor != XR_NULL_HANDLE ? "   anchored" : "");
        line = b;
    }
    GLuint ft = texture(S.font_img);
    if (ft && !line.empty()) {
        const float ch = 0.012f, cw = ch * 32.f / 56.f;
        const int n = (int)std::min<size_t>(line.size(), 110);
        std::vector<float> v;
        v.reserve(n * 30);
        const float x0 = -cw * n / 2;
        for (int i = 0; i < n; i++) {
            int c = (unsigned char)line[i];
            if (c < 32 || c > 127) c = '?';
            const int g = c - 32;
            const float u0 = (g % 16) / 16.f, u1 = u0 + 1 / 16.f, v0 = (g / 16) / 6.f, v1 = v0 + 1 / 6.f;
            const float x = x0 + i * cw;
            const float q[6][5] = {{x, 0, 0, u0, v1}, {x + cw, 0, 0, u1, v1}, {x + cw, ch, 0, u1, v0},
                                   {x, 0, 0, u0, v1}, {x + cw, ch, 0, u1, v0}, {x, ch, 0, u0, v0}};
            for (auto& r : q) v.insert(v.end(), r, r + 5);
        }
        float P[16];
        mat4(P, S.panel_R, along(0, -panel_h / 2 - 0.022f));
        mat4_mul(MVP, PV, P);
        glUniformMatrix4fv(S.t_mvp, 1, GL_FALSE, MVP);
        glUniform1f(S.t_alpha, 1);
        glBindTexture(GL_TEXTURE_2D, ft);
        glBindBuffer(GL_ARRAY_BUFFER, S.text_vbo);
        glBufferData(GL_ARRAY_BUFFER, v.size() * 4, v.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 20, (const void*)0);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 20, (const void*)12);
        glDrawArrays(GL_TRIANGLES, 0, n * 6);
    }

    // restore what the cell drawing expects
    glDisableVertexAttribArray(1);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
}
}  // namespace

void asm_draw(const float* PV, const float* eye) {
    if (!ASM_OVERLAY) draw_guide(PV, eye);  // with the overlay framework, overlay_draw() draws it
}

#if ASM_OVERLAY
namespace {
void overlay_init_guide(const OverlayHost&) {
    const int p = menu::page("Assembly guide");
    menu::link(menu::kRoot, "Assembly guide", p, 30, "assembly");
    menu::toggle(p, "Guide", [] { return S.active; }, [](bool v) { if (v != S.active) asm_toggle(); }, 10);
    menu::choice(p, "Step", [] { return S.titles.empty() ? std::string("no assembly.bin") : S.titles[S.step]; },
                 [](int d) { set_step(S.step + d); }, 20);
    menu::action(p, "Step list", [] { S.mode = LIST; S.list_sel = S.step; menu::close(); }, 25, "parts");
    menu::action(p, "Register to the table", [] { S.active = true; start_register(); menu::close(); }, 30, "place");
    menu::choice(p, "Pivot height",
                 [] { char b[32]; snprintf(b, sizeof b, "%.0f mm", S.h * 1000); return std::string(b); },
                 [](int d) { nudge_h(d * 0.001f); save_state(); }, 40);
    menu::toggle(p, "Insertion animation", [] { return S.animate; }, [](bool v) { S.animate = v; }, 50);
    menu::toggle(p, "Manual picture", [] { return S.picture; }, [](bool v) { S.picture = v; }, 60);
    menu::toggle(p, "Panel on the left hand", [] { return !S.pinned; }, [](bool v) { S.pinned = !v; }, 70);
    menu::action(p, "Clear touch-checks", [] {
        for (auto& v : S.passed) std::fill(v.begin(), v.end(), 0);
        save_state();
    }, 80, "reset");
}
bool overlay_wants_guide() { return asm_active(); }
Overlay kGuide = {"assembly", overlay_init_guide, nullptr, nullptr, nullptr, draw_guide, nullptr, overlay_wants_guide,
                  nullptr};
OverlayRegistrar kGuideReg(&kGuide);
}  // namespace
#endif

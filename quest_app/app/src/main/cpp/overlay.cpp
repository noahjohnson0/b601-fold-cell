// The overlay registry, the shared options file and the small drawing kit (overlay.h).
#include "overlay.h"

#include <android/log.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

#include "font_data.h"
#include "menu_icons.h"

#define OLOG(...) __android_log_print(ANDROID_LOG_INFO, "foldcell", __VA_ARGS__)

// -- registry ------------------------------------------------------------------------------------------
static std::vector<Overlay*>& registry() {
    static std::vector<Overlay*> r;
    return r;
}
void overlay_register(Overlay* o) { registry().push_back(o); }

static OverlayHost g_host;

namespace opt {
struct Val {
    bool is_num = true;
    double n = 0;
    std::string s;
};
static std::map<std::string, Val> g_opts;
static std::string g_path;

static void skip_ws(const std::string& t, size_t& i) {
    while (i < t.size() && (t[i] == ' ' || t[i] == '\n' || t[i] == '\r' || t[i] == '\t' || t[i] == ',')) i++;
}
static bool read_str(const std::string& t, size_t& i, std::string& out) {
    if (i >= t.size() || t[i] != '"') return false;
    out.clear();
    for (i++; i < t.size() && t[i] != '"'; i++) {
        if (t[i] == '\\' && i + 1 < t.size()) i++;
        out += t[i];
    }
    i++;
    return true;
}
// A flat JSON object of numbers, strings and booleans; anything nested is skipped.
static void parse(const std::string& t) {
    size_t i = t.find('{');
    if (i == std::string::npos) return;
    i++;
    while (true) {
        skip_ws(t, i);
        std::string k;
        if (!read_str(t, i, k)) return;
        skip_ws(t, i);
        if (i >= t.size() || t[i] != ':') return;
        i++;
        skip_ws(t, i);
        Val v;
        if (i < t.size() && t[i] == '"') {
            v.is_num = false;
            read_str(t, i, v.s);
        } else if (t.compare(i, 4, "true") == 0) {
            v.n = 1, i += 4;
        } else if (t.compare(i, 5, "false") == 0) {
            v.n = 0, i += 5;
        } else {
            char* end = nullptr;
            v.n = strtod(t.c_str() + i, &end);
            if (end == t.c_str() + i) return;
            i = end - t.c_str();
        }
        g_opts[k] = v;
    }
}
static void load(const char* dir) {
    if (!dir) return;
    g_path = std::string(dir) + "/options.json";
    FILE* f = fopen(g_path.c_str(), "rb");
    if (!f) { OLOG("no options.json: defaults"); return; }
    std::string t;
    char b[4096];
    size_t n;
    while ((n = fread(b, 1, sizeof b, f)) > 0) t.append(b, n);
    fclose(f);
    parse(t);
    OLOG("options.json: %zu options", g_opts.size());
}
std::string json() {
    std::string s = "{";
    bool first = true;
    for (auto& [k, v] : g_opts) {
        char b[64];
        s += first ? "" : ",";
        first = false;
        s += "\"" + k + "\":";
        if (v.is_num) {
            snprintf(b, sizeof b, "%.6g", v.n);
            s += b;
        } else {
            s += "\"" + v.s + "\"";
        }
    }
    return s + "}";
}
static void save() {
    if (g_path.empty()) return;
    std::string tmp = g_path + ".tmp", s = json();
    FILE* f = fopen(tmp.c_str(), "wb");
    if (!f) return;
    fwrite(s.data(), 1, s.size(), f);
    fclose(f);
    rename(tmp.c_str(), g_path.c_str());
    if (g_host.send) g_host.send("{\"type\":\"options\",\"options\":" + s + "}");
}
double num(const std::string& key, double def) {
    auto it = g_opts.find(key);
    return it != g_opts.end() && it->second.is_num ? it->second.n : def;
}
std::string str(const std::string& key, const std::string& def) {
    auto it = g_opts.find(key);
    return it != g_opts.end() && !it->second.is_num ? it->second.s : def;
}
void set(const std::string& key, double v) {
    Val& x = g_opts[key];
    x.is_num = true;
    x.n = v;
    save();
}
void set(const std::string& key, const std::string& v) {
    Val& x = g_opts[key];
    x.is_num = false;
    x.s = v;
    save();
}
}  // namespace opt

// -- main.cpp's calls ------------------------------------------------------------------------------------
void overlay_init(const OverlayHost& host) {
    g_host = host;
    opt::load(host.files_dir);
    for (Overlay* o : registry()) {
        OLOG("overlay %s", o->name);
        if (o->init) o->init(host);
    }
    if (host.send) host.send("{\"type\":\"options\",\"options\":" + opt::json() + "}");
}
bool overlay_message(const std::string& m) {
    // {"type":"options_set","options":{...flat...}}: the Mac sets options (scripted checks, tests)
    if (m.find("\"options_set\"") != std::string::npos) {
        const size_t k = m.find("\"options\"");
        if (k != std::string::npos) {
            opt::parse(m.substr(k + 9));
            opt::save();
        }
        return true;
    }
    for (Overlay* o : registry())
        if (o->message && o->message(m)) return true;
    return false;
}
void overlay_update(const UiFrame& f) {
    static double last_sent = 0;   // the Mac may start after the app, and UDP can drop one
    // frame rate: intervals between this frame's display time and the last, reported with the options
    static double last_disp = -1;
    static std::vector<float> iv;
    if (f.display_ms > 0 && last_disp > 0) iv.push_back((float)(f.display_ms - last_disp));
    last_disp = f.display_ms;
    if (g_host.send && f.now_ms - last_sent > 2000) {
        g_host.send("{\"type\":\"options\",\"options\":" + opt::json() + "}");
        if (!iv.empty()) {
            std::vector<float> s = iv;
            std::sort(s.begin(), s.end());
            double sum = 0;
            for (float x : s) sum += x;
            char b[160];
            snprintf(b, sizeof b, "{\"type\":\"perf\",\"frames\":%zu,\"mean_ms\":%.3f,\"p50_ms\":%.3f,\"p95_ms\":%.3f,\"max_ms\":%.3f}",
                     s.size(), sum / s.size(), s[s.size() / 2], s[(size_t)(s.size() * 0.95)], s.back());
            g_host.send(b);
            iv.clear();
        }
        last_sent = f.now_ms;
    }
    for (Overlay* o : registry())
        if (o->update) o->update(f);
}
void overlay_offscreen(const DrawSceneFn& d) {
    for (Overlay* o : registry())
        if (o->offscreen) o->offscreen(d);
}
void overlay_draw(const float* PV, const float* eye) {
    for (Overlay* o : registry())
        if (o->draw) o->draw(PV, eye);
}
bool overlay_captures_input() {
    for (Overlay* o : registry())
        if (o->captures_input && o->captures_input()) return true;
    return false;
}
bool overlay_wants_frame() {
    for (Overlay* o : registry())
        if (o->wants_frame && o->wants_frame()) return true;
    return false;
}
bool overlay_body_hidden(int body) {
    for (Overlay* o : registry())
        if (o->hides_body && o->hides_body(body)) return true;
    return false;
}

// -- drawing kit -------------------------------------------------------------------------------------------
namespace ui {
void mat_mul(float* o, const float* a, const float* b) {
    float r[16];
    for (int c = 0; c < 4; c++)
        for (int rr = 0; rr < 4; rr++) {
            float v = 0;
            for (int k = 0; k < 4; k++) v += a[k * 4 + rr] * b[c * 4 + k];
            r[c * 4 + rr] = v;
        }
    memcpy(o, r, sizeof r);
}
void mat_pose(float* m, const float* p, const float* q) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y + z * w);     m[2] = 2 * (x * z - y * w);     m[3] = 0;
    m[4] = 2 * (x * y - z * w);     m[5] = 1 - 2 * (x * x + z * z); m[6] = 2 * (y * z + x * w);     m[7] = 0;
    m[8] = 2 * (x * z + y * w);     m[9] = 2 * (y * z - x * w);     m[10] = 1 - 2 * (x * x + y * y); m[11] = 0;
    m[12] = p[0]; m[13] = p[1]; m[14] = p[2]; m[15] = 1;
}
void mat_scale_cols(float* m, float sx, float sy, float sz) {
    for (int r = 0; r < 3; r++) m[r] *= sx, m[4 + r] *= sy, m[8 + r] *= sz;
}
void quat_rotate(const float* q, const float* v, float* out) {
    float m[16];
    const float p0[3] = {0, 0, 0};
    mat_pose(m, p0, q);
    float r[3];
    for (int i = 0; i < 3; i++) r[i] = m[i] * v[0] + m[4 + i] * v[1] + m[8 + i] * v[2];
    memcpy(out, r, sizeof r);
}
void quat_mul(const float* a, const float* b, float* o) {
    float r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
    memcpy(o, r, sizeof r);
}
void quat_from_basis(const float* x, const float* y, const float* z, float* q) {
    const float m00 = x[0], m11 = y[1], m22 = z[2];
    const float tr = m00 + m11 + m22;
    if (tr > 0) {
        float s = sqrtf(tr + 1) * 2;
        q[3] = 0.25f * s, q[0] = (y[2] - z[1]) / s, q[1] = (z[0] - x[2]) / s, q[2] = (x[1] - y[0]) / s;
    } else if (m00 > m11 && m00 > m22) {
        float s = sqrtf(1 + m00 - m11 - m22) * 2;
        q[3] = (y[2] - z[1]) / s, q[0] = 0.25f * s, q[1] = (y[0] + x[1]) / s, q[2] = (z[0] + x[2]) / s;
    } else if (m11 > m22) {
        float s = sqrtf(1 + m11 - m00 - m22) * 2;
        q[3] = (z[0] - x[2]) / s, q[0] = (y[0] + x[1]) / s, q[1] = 0.25f * s, q[2] = (z[1] + y[2]) / s;
    } else {
        float s = sqrtf(1 + m22 - m00 - m11) * 2;
        q[3] = (x[1] - y[0]) / s, q[0] = (z[0] + x[2]) / s, q[1] = (z[1] + y[2]) / s, q[2] = 0.25f * s;
    }
}
void face_toward(const float* at, const float* eye, float tilt, float* q) {
    float zx = eye[0] - at[0], zz = eye[2] - at[2];
    float n = sqrtf(zx * zx + zz * zz);
    if (n < 1e-6f) zx = 0, zz = 1, n = 1;
    zx /= n, zz /= n;
    // yaw-only basis: z toward the eye, y up, x = y cross z
    const float c = cosf(tilt), s = sinf(tilt);
    const float x[3] = {zz, 0, -zx};
    const float y[3] = {-s * zx, c, -s * zz};   // up tilted back by `tilt` about x
    const float z[3] = {c * zx, s, c * zz};
    quat_from_basis(x, y, z, q);
}

static GLuint compile_prog(const char* vs, const char* fs) {
    auto sh = [](GLenum t, const char* src) {
        GLuint s = glCreateShader(t);
        glShaderSource(s, 1, &src, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[512];
            glGetShaderInfoLog(s, sizeof log, nullptr, log);
            OLOG("overlay shader: %s", log);
        }
        return s;
    };
    GLuint p = glCreateProgram();
    glAttachShader(p, sh(GL_VERTEX_SHADER, vs));
    glAttachShader(p, sh(GL_FRAGMENT_SHADER, fs));
    glLinkProgram(p);
    return p;
}

static GLuint g_quad = 0, g_flat = 0, g_vbo = 0;
static GLint q_mvp, q_tex, q_alpha, q_flip, f_mvp, f_rgba, f_size;
static void ensure() {
    if (g_quad) return;
    g_quad = compile_prog(R"(#version 300 es
layout(location = 0) in vec3 pos;
uniform mat4 mvp;
uniform float flip;
out vec2 uv;
void main() {
    uv = vec2(pos.x + 0.5, flip > 0.5 ? pos.y + 0.5 : 0.5 - pos.y);
    gl_Position = mvp * vec4(pos, 1.0);
})",
                          R"(#version 300 es
precision mediump float;
in vec2 uv;
uniform sampler2D tex;
uniform float alpha;
out vec4 o;
void main() { vec4 c = texture(tex, uv); o = vec4(c.rgb, c.a * alpha); })");
    q_mvp = glGetUniformLocation(g_quad, "mvp");
    q_tex = glGetUniformLocation(g_quad, "tex");
    q_alpha = glGetUniformLocation(g_quad, "alpha");
    q_flip = glGetUniformLocation(g_quad, "flip");
    g_flat = compile_prog(R"(#version 300 es
layout(location = 0) in vec3 pos;
uniform mat4 mvp;
uniform float size;
void main() { gl_Position = mvp * vec4(pos, 1.0); gl_PointSize = size; })",
                          R"(#version 300 es
precision mediump float;
uniform vec4 rgba;
out vec4 o;
void main() { o = rgba; })");
    f_mvp = glGetUniformLocation(g_flat, "mvp");
    f_rgba = glGetUniformLocation(g_flat, "rgba");
    f_size = glGetUniformLocation(g_flat, "size");
    glGenBuffers(1, &g_vbo);
}

static void put(const float* v, int n) {
    glBindBuffer(GL_ARRAY_BUFFER, g_vbo);
    glBufferData(GL_ARRAY_BUFFER, n * 3 * sizeof(float), v, GL_STREAM_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, nullptr);
    for (int a = 1; a < 3; a++) glDisableVertexAttribArray(a);
}

void draw_quad(const float* PV, const float* p, const float* q, float w, float h, GLuint tex, float alpha,
               bool nearest, bool gl_rows) {
    ensure();
    float M[16], MVP[16];
    mat_pose(M, p, q);
    mat_scale_cols(M, w, h, 1);
    mat_mul(MVP, PV, M);
    const float v[18] = {-0.5f, -0.5f, 0, 0.5f, -0.5f, 0, 0.5f, 0.5f, 0, -0.5f, -0.5f, 0, 0.5f, 0.5f, 0, -0.5f, 0.5f, 0};
    glUseProgram(g_quad);
    glUniformMatrix4fv(q_mvp, 1, GL_FALSE, MVP);
    glUniform1f(q_alpha, alpha);
    glUniform1f(q_flip, gl_rows ? 1.f : 0.f);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, nearest ? GL_NEAREST : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, nearest ? GL_NEAREST : GL_LINEAR);
    glUniform1i(q_tex, 0);
    put(v, 6);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDisable(GL_BLEND);
}
void draw_line(const float* PV, const float* a, const float* b, const float* rgba) {
    ensure();
    const float v[6] = {a[0], a[1], a[2], b[0], b[1], b[2]};
    glUseProgram(g_flat);
    glUniformMatrix4fv(f_mvp, 1, GL_FALSE, PV);
    glUniform4fv(f_rgba, 1, rgba);
    glUniform1f(f_size, 1.f);
    put(v, 2);
    glLineWidth(2.f);
    glDrawArrays(GL_LINES, 0, 2);
}
void draw_dot(const float* PV, const float* p, float size_px, const float* rgba) {
    ensure();
    glUseProgram(g_flat);
    glUniformMatrix4fv(f_mvp, 1, GL_FALSE, PV);
    glUniform4fv(f_rgba, 1, rgba);
    glUniform1f(f_size, size_px);
    put(p, 1);
    glDrawArrays(GL_POINTS, 0, 1);
}
bool ray_quad(const float* p, const float* q, const float* c, const float* cq, float w, float h, float& dist,
              float& u, float& v) {
    const float fwd[3] = {0, 0, -1}, up[3] = {0, 0, 1};
    float d[3], n[3];
    quat_rotate(q, fwd, d);
    quat_rotate(cq, up, n);
    const float dn = d[0] * n[0] + d[1] * n[1] + d[2] * n[2];
    if (fabsf(dn) < 1e-6f) return false;
    const float t = ((c[0] - p[0]) * n[0] + (c[1] - p[1]) * n[1] + (c[2] - p[2]) * n[2]) / dn;
    if (t <= 0) return false;
    const float hit[3] = {p[0] + t * d[0] - c[0], p[1] + t * d[1] - c[1], p[2] + t * d[2] - c[2]};
    const float iq[4] = {-cq[0], -cq[1], -cq[2], cq[3]};
    float loc[3];
    quat_rotate(iq, hit, loc);
    u = loc[0] / w + 0.5f;
    v = 0.5f - loc[1] / h;
    dist = t;
    return u >= 0 && u <= 1 && v >= 0 && v <= 1;
}
}  // namespace ui

// -- canvas --------------------------------------------------------------------------------------------------
void Canvas::resize(int w_, int h_) {
    w = w_, h = h_;
    px.assign((size_t)w * h * 4, 0);
}
void Canvas::clear(uint32_t c) {
    for (size_t i = 0; i < px.size(); i += 4) {
        px[i] = c >> 24, px[i + 1] = c >> 16, px[i + 2] = c >> 8, px[i + 3] = c;
    }
}
static inline void blend(uint8_t* d, uint32_t c, float a) {
    const float ca = a * (c & 255) / 255.f;
    d[0] = (uint8_t)(d[0] + ((c >> 24 & 255) - d[0]) * ca);
    d[1] = (uint8_t)(d[1] + ((c >> 16 & 255) - d[1]) * ca);
    d[2] = (uint8_t)(d[2] + ((c >> 8 & 255) - d[2]) * ca);
    d[3] = (uint8_t)(d[3] + (255 - d[3]) * ca);
}
void Canvas::rect(int x0, int y0, int rw, int rh, uint32_t c, int r) {
    for (int y = y0 < 0 ? 0 : y0; y < y0 + rh && y < h; y++)
        for (int x = x0 < 0 ? 0 : x0; x < x0 + rw && x < w; x++) {
            float a = 1;
            if (r > 0) {  // rounded corners, antialiased
                const float cx = x + 0.5f < x0 + r ? x0 + r : (x + 0.5f > x0 + rw - r ? x0 + rw - r : x + 0.5f);
                const float cy = y + 0.5f < y0 + r ? y0 + r : (y + 0.5f > y0 + rh - r ? y0 + rh - r : y + 0.5f);
                const float dd = hypotf(x + 0.5f - cx, y + 0.5f - cy);
                a = dd > r ? (dd > r + 1 ? 0 : r + 1 - dd) : 1;
            }
            if (a > 0) blend(&px[((size_t)y * w + x) * 4], c, a);
        }
}
int Canvas::line_height(float s) { return (int)((kFontAscent + kFontDescent) * s); }
int Canvas::text_width(const std::string& s, float sc) const {
    int x = 0;
    for (char ch : s) {
        const int g = (unsigned char)ch - 32;
        if (g >= 0 && g < 95) x += kFontGlyph[g][5];
    }
    return (int)(x * sc);
}
int Canvas::text(int x, int y, const std::string& s, uint32_t c, float sc) {
    float pen = x;
    for (char ch : s) {
        const int g = (unsigned char)ch - 32;
        if (g < 0 || g >= 95) continue;
        const int16_t* G = kFontGlyph[g];
        const int gw = (int)ceilf(G[1] * sc), gh = (int)ceilf(G[2] * sc);
        for (int yy = 0; yy < gh; yy++)
            for (int xx = 0; xx < gw; xx++) {
                const int X = (int)(pen + G[3] * sc) + xx, Y = y + (int)(G[4] * sc) + yy;
                if (X < 0 || Y < 0 || X >= w || Y >= h) continue;
                const int sx = (int)(xx / sc), sy = (int)(yy / sc);
                if (sx >= G[1] || sy >= G[2]) continue;
                const uint8_t a = kFontAtlas[sy * kFontAtlasW + G[0] + sx];
                if (a) blend(&px[((size_t)Y * w + X) * 4], c, a / 255.f);
            }
        pen += G[5] * sc;
    }
    return (int)(pen - x);
}
void Canvas::icon(int x, int y, const char* name, uint32_t c, int size) {
    int k = -1;
    for (int i = 0; i < kIconCount; i++)
        if (strcmp(kIconNames[i], name) == 0) k = i;
    if (k < 0) return;
    for (int yy = 0; yy < size; yy++)
        for (int xx = 0; xx < size; xx++) {   // bilinear from the kIconPx tile
            const float sx = (xx + 0.5f) * kIconPx / size - 0.5f, sy = (yy + 0.5f) * kIconPx / size - 0.5f;
            const int x0 = std::max(0, std::min(kIconPx - 2, (int)floorf(sx))), y0 = std::max(0, std::min(kIconPx - 2, (int)floorf(sy)));
            const float fx = std::min(1.f, std::max(0.f, sx - x0)), fy = std::min(1.f, std::max(0.f, sy - y0));
            auto at = [&](int ax, int ay) { return (float)kIconAtlas[ay * kIconPx * kIconCount + k * kIconPx + ax]; };
            const float a = (at(x0, y0) * (1 - fx) + at(x0 + 1, y0) * fx) * (1 - fy) +
                            (at(x0, y0 + 1) * (1 - fx) + at(x0 + 1, y0 + 1) * fx) * fy;
            const int X = x + xx, Y = y + yy;
            if (a > 0 && X >= 0 && Y >= 0 && X < w && Y < h) blend(&px[((size_t)Y * w + X) * 4], c, a / 255.f);
        }
}
void Canvas::upload() {
    if (!tex) glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    // canvas colours are display (sRGB) values; the swapchain is sRGB
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

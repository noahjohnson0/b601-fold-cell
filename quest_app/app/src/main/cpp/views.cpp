// Camera panels: the policy cameras (HIGH, WRIST on arms A and B) as panels in the headset, and the
// cell-parts visibility. The cameras come from <files>/scene.txt (foldcell/teleop/views.py writes it
// beside scene.bin): pose on a parent body, lens, native size, policy crop, bodies to leave out.
//
// Source "headset": each view is rendered here from the streamed scene, one camera per frame in
// turn (at 72-120 Hz that is 24-40 Hz a view; the real cameras run at 30): a pinhole source at
// SRC_SCALE x the picture, then a warp pass into the picture through the camera's lens model (the
// same mapping as RealCameras (foldcell/real_cell/cameras.py): pinhole, or equidistant with angle linear in picture
// radius) and its crop. Crop "policy" is the 224 x 224 frame the policy gets (centre square, or
// the whole 16:9 picture letterboxed: layout.POLICY_CROP), drawn texel for texel; "full" is the
// whole 16:9 sensor picture.
// Source "policy": JPEG frames the Mac renders with RealCameras itself ("FCIM" datagrams).
//
// Options (options.json): view.<camera> 0/1, views.layout cell|wrist|room, views.size (m, panel
// width), views.distance (m), views.crop policy|full, views.source headset|policy,
// views.room_x/_y/_z/_yaw (the room layout's place), hide.<group> 0/1 for parts of the cell.
// Shortcuts with the menu closed: RIGHT stick left/right cycles which views show, up/down changes
// the panel size; LEFT stick left/right cycles the layout.
//
// Latency: each new view frame on screen is reported as {"type":"vshown","cam","src","id","dt"},
// dt = this frame's display time minus that of the first frame that drew the scene from the same
// pose packet (both headset clock): the view's lag behind the scene.
#include <android/imagedecoder.h>
#include <android/log.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "menu.h"
#include "overlay.h"

#define VLOG(...) __android_log_print(ANDROID_LOG_INFO, "foldcell", __VA_ARGS__)

namespace {
constexpr int kPolicyPx = 224;      // = foldcell.real_cell.cameras.IMAGE: the square frame size
constexpr float kSrcScale = 2.0f;   // RealCameras.SRC_SCALE: source render x the picture
constexpr float kFullSrcScale = 1.5f;
constexpr float kNear = 0.01f, kFar = 30.f;
constexpr float kPi = 3.14159265f;

struct Cam {
    std::string name;
    int parent = 0;
    float pos[3] = {0, 0, 0}, quat[4] = {0, 0, 0, 1};
    bool equidistant = false;
    float fov = 60;                 // deg: vertical (pinhole) or horizontal (equidistant)
    int native_w = 1920, native_h = 1080;
    std::string crop = "pad";       // policy crop: pad | center
    std::vector<int> hide;
    // render targets
    GLuint src_fbo = 0, src_tex = 0, src_depth = 0, out_fbo = 0, out_tex = 0;
    int sw = 0, sh = 0, ow = 0, oh = 0;
    std::string built;              // the mode the targets were built for
    // picture in the out frame (GL coords), lens numbers for the warp
    float pic[4] = {0, 0, 0, 0}, tanp[2] = {1, 1}, srctan[2] = {1, 1}, k = 0;
    uint32_t seq = 0;               // pose seq the out texture was rendered from
    bool have = false, reported = true;
    // streamed (policy-exact)
    GLuint stream_tex = 0;
    int stream_w = 0, stream_h = 0;
    uint32_t stream_seq = 0;
    bool stream_have = false, stream_reported = true;
    std::vector<uint8_t> stream_rgba;
    Canvas caption;
    std::string caption_text;
};

std::vector<Cam> g_cams;
std::vector<std::string> g_body_name, g_body_group;
std::vector<uint8_t> g_hidden;     // per body, from hide.<group>
std::vector<std::string> g_groups;
OverlayHost g_host;
UiFrame g_f;
std::vector<float> g_poses;
int g_next = 0;
GLuint g_warp = 0, g_tri = 0;
GLint w_src, w_pic, w_tan, w_srctan, w_k, w_lens;
std::map<uint32_t, double> g_first_shown;   // pose seq -> display ms of the first frame drawing it
uint32_t g_last_seq = 0xFFFFFFFF;
bool g_dump = false;
std::string g_dump_tag;
int g_cell_body = -1;
float g_panels_at[3] = {0.465f, 0.f, 0.30f};   // cell frame, from scene.txt "panels" (layout)
int g_stick_was[2][2] = {{0, 0}, {0, 0}};

const char* kLayouts[] = {"cell", "wrist", "room"};
const float kSizes[] = {0.12f, 0.16f, 0.20f, 0.25f, 0.30f, 0.40f, 0.50f};
const float kDists[] = {0.0f, 0.1f, 0.25f, 0.4f, 0.6f, 0.8f, 1.0f};

bool enabled(const Cam& c) { return opt::num("view." + c.name, 1) != 0; }
std::string layout_opt() { return opt::str("views.layout", "cell"); }
float size_opt() { return (float)opt::num("views.size", 0.20); }
float dist_opt() { return (float)opt::num("views.distance", 0.25); }
bool policy_crop() { return opt::str("views.crop", "policy") == "policy"; }
bool streamed() { return opt::str("views.source", "headset") == "policy"; }

std::string label(const std::string& cam) {
    if (cam == "high") return "High (mast)";
    if (cam == "left_wrist") return "Left wrist (A)";
    if (cam == "right_wrist") return "Right wrist (B)";
    return cam;
}

// -- scene.txt ----------------------------------------------------------------------------------------
void load_meta(const char* dir) {
    if (!dir) return;
    FILE* f = fopen((std::string(dir) + "/scene.txt").c_str(), "rb");
    if (!f) { VLOG("no scene.txt: no camera views"); return; }
    char line[2048];
    while (fgets(line, sizeof line, f)) {
        std::istringstream in(line);
        std::string kind;
        in >> kind;
        if (kind == "body") {
            int i;
            std::string name, group;
            in >> i >> name >> group;
            if (i >= (int)g_body_name.size()) g_body_name.resize(i + 1), g_body_group.resize(i + 1);
            g_body_name[i] = name, g_body_group[i] = group;
            if (name == "world" || (g_cell_body < 0 && name == "fx_table")) g_cell_body = i;
        } else if (kind == "panels") {
            in >> g_panels_at[0] >> g_panels_at[1] >> g_panels_at[2];
        } else if (kind == "camera") {
            Cam c;
            in >> c.name >> c.parent;
            std::string key;
            while (in >> key) {
                if (key == "pos") in >> c.pos[0] >> c.pos[1] >> c.pos[2];
                else if (key == "quat") in >> c.quat[0] >> c.quat[1] >> c.quat[2] >> c.quat[3];
                else if (key == "lens") { std::string l; in >> l; c.equidistant = l == "equidistant"; }
                else if (key == "fov") in >> c.fov;
                else if (key == "native") in >> c.native_w >> c.native_h;
                else if (key == "crop") in >> c.crop;
                else if (key == "hide") { int b; while (in >> b) c.hide.push_back(b); }
            }
            g_cams.push_back(c);
        }
    }
    fclose(f);
    for (auto& g : g_body_group)
        if (std::find(g_groups.begin(), g_groups.end(), g) == g_groups.end()) g_groups.push_back(g);
    VLOG("scene.txt: %zu bodies, %zu cameras", g_body_name.size(), g_cams.size());
}

void refresh_hidden() {
    g_hidden.assign(g_body_group.size(), 0);
    for (size_t b = 0; b < g_body_group.size(); b++)
        g_hidden[b] = opt::num("hide." + g_body_group[b], g_body_group[b] == "floor" ? 1 : 0) != 0;
}

// -- the lens and crop of a camera in the current mode ----------------------------------------------------
void setup(Cam& c) {
    const bool pol = policy_crop();
    const int full_px = (int)opt::num("views.full_px", 640);
    int fw, fh, pw, ph;   // frame and picture, px
    if (pol) {
        fw = fh = kPolicyPx;
        pw = kPolicyPx;
        ph = c.crop == "center" ? kPolicyPx : (int)lroundf(kPolicyPx * 9.f / 16.f);
    } else {
        fw = pw = full_px;
        fh = ph = (int)lroundf(full_px * (float)c.native_h / c.native_w);
    }
    const float aspect_native = (float)c.native_w / c.native_h;
    const float vis = pol && c.crop == "center" ? (float)pw / (pw * aspect_native) : 1.f;   // fraction of the width kept
    if (!c.equidistant) {
        c.tanp[1] = tanf(c.fov * kPi / 360.f);                       // the height is always the full height
        c.tanp[0] = c.tanp[1] * pw / ph;
        c.srctan[0] = c.tanp[0], c.srctan[1] = c.tanp[1];
    } else {
        const float hfov = c.fov * vis * kPi / 180.f;               // across the picture
        c.k = hfov / pw;
        const float half_w = hfov / 2, corner = half_w * hypotf(pw, ph) / pw, phi = atan2f(ph, pw);
        const float need_y = fmaxf(tanf(corner) * sinf(phi), tanf(half_w * ph / pw)), need_x = tanf(corner) * cosf(phi);
        c.srctan[1] = fmaxf(need_y, need_x * ph / pw) * 1.02f;       // RealCameras' source pinhole
        c.srctan[0] = c.srctan[1] * pw / ph;
    }
    const float sc = pol ? kSrcScale : kFullSrcScale;
    const int sw = (int)lroundf(sc * pw), sh = (int)lroundf(sc * ph);
    c.pic[0] = 0, c.pic[2] = pw, c.pic[3] = ph;
    c.pic[1] = (float)(fh - (fh - ph) / 2 - ph);   // GL: from the bottom (top bar = (fh - ph) // 2)
    char key[64];
    snprintf(key, sizeof key, "%dx%d/%dx%d", fw, fh, sw, sh);
    if (c.built == key) return;
    auto tex = [](GLuint& t, int w, int h) {
        if (!t) glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        // sRGB storage: the scene shader writes linear colour, encoded on store and decoded on sampling,
        // so the panel shows what the eyes would and a read-back is display values, as RealCameras' are
        glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    };
    tex(c.src_tex, sw, sh);
    tex(c.out_tex, fw, fh);
    if (!c.src_depth) glGenRenderbuffers(1, &c.src_depth);
    glBindRenderbuffer(GL_RENDERBUFFER, c.src_depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, sw, sh);
    if (!c.src_fbo) glGenFramebuffers(1, &c.src_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, c.src_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, c.src_tex, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, c.src_depth);
    if (!c.out_fbo) glGenFramebuffers(1, &c.out_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, c.out_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, c.out_tex, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    c.sw = sw, c.sh = sh, c.ow = fw, c.oh = fh;
    c.built = key;
    c.have = false;
    VLOG("view %s: frame %dx%d picture %dx%d source %dx%d tan %.4f %.4f", c.name.c_str(), fw, fh, pw, ph, sw, sh,
         c.srctan[0], c.srctan[1]);
}

void ensure_warp() {
    if (g_warp) return;
    const char* vs = R"(#version 300 es
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
})";
    const char* fs = R"(#version 300 es
precision highp float;
uniform sampler2D src;
uniform vec4 pic;      // x0, y0 (GL, from the bottom), width, height in frame pixels
uniform vec2 tanp;     // pinhole: half-extent tangents of the picture
uniform vec2 srctan;   // the source pinhole's half-extent tangents
uniform float k;       // equidistant: rad per picture pixel
uniform int lens;      // 0 pinhole, 1 equidistant
out vec4 o;
void main() {
    vec2 f = gl_FragCoord.xy;
    if (f.x < pic.x || f.y < pic.y || f.x > pic.x + pic.z || f.y > pic.y + pic.w) { o = vec4(0, 0, 0, 1); return; }
    float a = (f.x - pic.x) - 0.5 * pic.z;   // picture px, right +
    float b = 0.5 * pic.w - (f.y - pic.y);   // picture px, down +
    vec2 xy;
    if (lens == 1) {
        float r = length(vec2(a, b));
        float s = r > 1e-6 ? tan(r * k) / r : k;
        xy = vec2(a, b) * s;
    } else {
        xy = vec2(a / (0.5 * pic.z) * tanp.x, b / (0.5 * pic.w) * tanp.y);
    }
    vec2 uv = vec2(0.5 + 0.5 * xy.x / srctan.x, 0.5 - 0.5 * xy.y / srctan.y);
    o = vec4(texture(src, uv).rgb, 1.0);
})";
    auto sh = [](GLenum t, const char* s) {
        GLuint x = glCreateShader(t);
        glShaderSource(x, 1, &s, nullptr);
        glCompileShader(x);
        GLint ok = 0;
        glGetShaderiv(x, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[512];
            glGetShaderInfoLog(x, sizeof log, nullptr, log);
            VLOG("warp shader: %s", log);
        }
        return x;
    };
    g_warp = glCreateProgram();
    glAttachShader(g_warp, sh(GL_VERTEX_SHADER, vs));
    glAttachShader(g_warp, sh(GL_FRAGMENT_SHADER, fs));
    glLinkProgram(g_warp);
    w_src = glGetUniformLocation(g_warp, "src");
    w_pic = glGetUniformLocation(g_warp, "pic");
    w_tan = glGetUniformLocation(g_warp, "tanp");
    w_srctan = glGetUniformLocation(g_warp, "srctan");
    w_k = glGetUniformLocation(g_warp, "k");
    w_lens = glGetUniformLocation(g_warp, "lens");
    glGenVertexArrays(1, &g_tri);
}

// The camera's view-projection in stage space, from its parent body's streamed pose.
bool camera_pv(const Cam& c, float* PV, float* eye) {
    if ((int)g_poses.size() < (c.parent + 1) * 7) return false;
    const float* bp = &g_poses[c.parent * 7];
    float q[4], p[3];
    ui::quat_mul(bp + 3, c.quat, q);
    ui::quat_rotate(bp + 3, c.pos, p);
    for (int i = 0; i < 3; i++) p[i] += bp[i];
    float T[16], V[16];
    ui::mat_pose(T, p, q);
    for (int r = 0; r < 3; r++)
        for (int cc = 0; cc < 3; cc++) V[cc * 4 + r] = T[r * 4 + cc];
    for (int r = 0; r < 3; r++) V[12 + r] = -(V[r] * p[0] + V[4 + r] * p[1] + V[8 + r] * p[2]);
    V[3] = V[7] = V[11] = 0, V[15] = 1;
    float P[16] = {0};
    P[0] = 1 / c.srctan[0];
    P[5] = 1 / c.srctan[1];
    P[10] = -(kFar + kNear) / (kFar - kNear);
    P[11] = -1;
    P[14] = -2 * kFar * kNear / (kFar - kNear);
    ui::mat_mul(PV, P, V);
    memcpy(eye, p, sizeof p);
    return true;
}

void render_cam(Cam& c, const DrawSceneFn& draw) {
    setup(c);
    float PV[16], eye[3];
    if (!camera_pv(c, PV, eye)) return;
    std::vector<uint8_t> hide(g_poses.size() / 7, 0);
    for (int b : c.hide)
        if (b >= 0 && b < (int)hide.size()) hide[b] = 1;
    glBindFramebuffer(GL_FRAMEBUFFER, c.src_fbo);
    glViewport(0, 0, c.sw, c.sh);
    glClearColor(0.62f, 0.64f, 0.67f, 1);   // the room the real camera would see past the floor
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    draw(PV, eye, hide.data());
    // warp into the picture
    ensure_warp();
    glBindFramebuffer(GL_FRAMEBUFFER, c.out_fbo);
    glViewport(0, 0, c.ow, c.oh);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(g_warp);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, c.src_tex);
    glUniform1i(w_src, 0);
    glUniform4fv(w_pic, 1, c.pic);
    glUniform2fv(w_tan, 1, c.tanp);
    glUniform2fv(w_srctan, 1, c.srctan);
    glUniform1f(w_k, c.k);
    glUniform1i(w_lens, c.equidistant ? 1 : 0);
    glBindVertexArray(g_tri);
    for (int a = 0; a < 3; a++) glDisableVertexAttribArray(a);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    c.seq = g_f.pose_seq;
    c.have = true;
    c.reported = false;
}

void write_dump(Cam& c) {
    const bool st = streamed();
    int w, h;
    std::vector<uint8_t> px;
    if (st) {
        if (!c.stream_have) return;
        w = c.stream_w, h = c.stream_h;
        px = c.stream_rgba;
    } else {
        if (!c.have) return;
        w = c.ow, h = c.oh;
        px.resize((size_t)w * h * 4);
        glBindFramebuffer(GL_FRAMEBUFFER, c.out_fbo);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        for (int y = 0; y < h / 2; y++)   // to rows from the top, as an image
            std::swap_ranges(px.begin() + (size_t)y * w * 4, px.begin() + (size_t)(y + 1) * w * 4,
                             px.begin() + (size_t)(h - 1 - y) * w * 4);
    }
    const std::string base = std::string(g_host.files_dir) + "/views_" + c.name;
    FILE* f = fopen((base + ".rgba").c_str(), "wb");
    if (!f) return;
    fwrite(px.data(), 1, px.size(), f);
    fclose(f);
    f = fopen((base + ".txt").c_str(), "wb");
    if (f) {
        fprintf(f, "w %d\nh %d\nseq %u\nsource %s\ncrop %s\ntag %s\n", w, h, st ? c.stream_seq : c.seq,
                st ? "policy" : "headset", policy_crop() ? "policy" : "full", g_dump_tag.c_str());
        fclose(f);
    }
}

// -- panels ---------------------------------------------------------------------------------------------------
void caption(Cam& c, bool stale) {
    std::string t = label(c.name) + (streamed() ? "  policy-exact" : "") + (stale ? "  (no frames)" : "");
    if (t == c.caption_text && c.caption.tex) return;
    c.caption.resize(512, 52);
    c.caption.clear(0x00000000);
    c.caption.rect(0, 0, 512, 52, 0x1C2026D0, 14);
    c.caption.text(16, (52 - Canvas::line_height(0.9f)) / 2, t, stale ? 0xF0A050FF : 0xE8EBEEFF, 0.9f);
    c.caption.upload();
    c.caption_text = t;
}

void send_vshown(const Cam& c, uint32_t seq, const char* src) {
    auto it = g_first_shown.find(seq);
    if (it == g_first_shown.end() || g_f.display_ms < 0) return;
    char b[192];
    snprintf(b, sizeof b, "{\"type\":\"vshown\",\"cam\":\"%s\",\"src\":\"%s\",\"id\":%u,\"dt\":%.3f}", c.name.c_str(), src,
             seq, g_f.display_ms - it->second);
    if (g_host.send) g_host.send(b);
}

void draw(const float* PV, const float*) {
    if (g_cams.empty() || !g_f.head_valid) return;
    std::vector<Cam*> on;
    for (const char* n : {"left_wrist", "high", "right_wrist"})   // left to right as the operator sees them
        for (auto& c : g_cams)
            if (c.name == n && enabled(c)) on.push_back(&c);
    if (on.empty()) return;
    const bool st = streamed(), pol = policy_crop() || st;
    const std::string lay = layout_opt();
    float w = size_opt() * (lay == "wrist" ? 0.5f : 1.f);
    float centre[3], q[4], xaxis[3];
    if (lay == "wrist") {
        const UiHand& L = g_f.hand[0];
        if (!L.valid) return;
        centre[0] = L.grip_p[0], centre[1] = L.grip_p[1] + 0.07f + w * 0.4f, centre[2] = L.grip_p[2];
        ui::face_toward(centre, g_f.head_p, 0.3f, q);
    } else if (lay == "room") {
        centre[0] = (float)opt::num("views.room_x", 0), centre[1] = (float)opt::num("views.room_y", 1.4);
        centre[2] = (float)opt::num("views.room_z", -1.0);
        const float yaw = (float)opt::num("views.room_yaw", 0);
        q[0] = 0, q[1] = sinf(yaw / 2), q[2] = 0, q[3] = cosf(yaw / 2);
    } else {   // cell: above the far edge of the folding panel, facing the operator
        if (g_cell_body < 0 || (int)g_poses.size() < (g_cell_body + 1) * 7) return;
        const float* cp = &g_poses[g_cell_body * 7];
        const float local[3] = {g_panels_at[0] + dist_opt(), g_panels_at[1], g_panels_at[2] + 0.5f * w};
        ui::quat_rotate(cp + 3, local, centre);
        for (int i = 0; i < 3; i++) centre[i] += cp[i];
        ui::face_toward(centre, g_f.head_p, 0.f, q);
    }
    const float x0[3] = {1, 0, 0};
    ui::quat_rotate(q, x0, xaxis);
    float maxh = 0;
    for (Cam* c : on) maxh = fmaxf(maxh, pol ? w : w * (float)c->native_h / c->native_w);
    const float gap = w * 1.06f;
    for (size_t i = 0; i < on.size(); i++) {
        Cam& c = *on[i];
        const float off = (i - (on.size() - 1) / 2.f) * gap;
        float p[3];
        for (int k = 0; k < 3; k++) p[k] = centre[k] + off * xaxis[k];
        GLuint tex = 0;
        float h = w;
        bool gl_rows = true, stale = false;
        if (st) {
            tex = c.stream_tex;
            stale = !c.stream_have;
            gl_rows = false;   // decoded image: first row at the top
            if (c.stream_have && !c.stream_reported) {
                send_vshown(c, c.stream_seq, "policy");
                c.stream_reported = true;
            }
        } else {
            tex = c.out_tex;
            stale = !c.have;
            h = w * c.oh / std::max(1, c.ow);
            if (c.have && !c.reported) {
                send_vshown(c, c.seq, "headset");
                c.reported = true;
            }
        }
        if (tex && !stale) ui::draw_quad(PV, p, q, w, h, tex, 1.f, pol, gl_rows);
        caption(c, stale);
        const float ch = w * 52.f / 512.f;
        float cp[3];
        const float up0[3] = {0, 1, 0};
        float up[3];
        ui::quat_rotate(q, up0, up);
        for (int k = 0; k < 3; k++) cp[k] = p[k] + (0.5f * maxh + 0.6f * ch) * up[k];
        ui::draw_quad(PV, cp, q, w, ch, c.caption.tex);
    }
}

// -- input, options, menu ---------------------------------------------------------------------------------------
void cycle_views(int dir) {
    // all -> high -> wrists -> none
    const int n = 4;
    int cur = 0;
    const bool hi = opt::num("view.high", 1) != 0, lw = opt::num("view.left_wrist", 1) != 0,
               rw = opt::num("view.right_wrist", 1) != 0;
    if (hi && lw && rw) cur = 0;
    else if (hi && !lw && !rw) cur = 1;
    else if (!hi && lw && rw) cur = 2;
    else if (!hi && !lw && !rw) cur = 3;
    const int nx = ((cur + dir) % n + n) % n;
    opt::set("view.high", nx == 0 || nx == 1 ? 1 : 0);
    opt::set("view.left_wrist", nx == 0 || nx == 2 ? 1 : 0);
    opt::set("view.right_wrist", nx == 0 || nx == 2 ? 1 : 0);
}
void step_list(const char* key, const float* vals, int n, float def, int dir) {
    const float cur = (float)opt::num(key, def);
    int i = 0;
    for (int j = 0; j < n; j++)
        if (fabsf(vals[j] - cur) < fabsf(vals[i] - cur)) i = j;
    i = std::min(n - 1, std::max(0, i + dir));
    opt::set(key, vals[i]);
}
void place_room() {
    const float fwd0[3] = {0, 0, -1};
    float fwd[3];
    ui::quat_rotate(g_f.head_q, fwd0, fwd);
    float n = sqrtf(fwd[0] * fwd[0] + fwd[2] * fwd[2]);
    if (n < 1e-3f) fwd[0] = 0, fwd[2] = -1, n = 1;
    const float d = 0.6f + dist_opt();
    opt::set("views.room_x", g_f.head_p[0] + d * fwd[0] / n);
    opt::set("views.room_y", g_f.head_p[1] - 0.1);
    opt::set("views.room_z", g_f.head_p[2] + d * fwd[2] / n);
    opt::set("views.room_yaw", atan2f(-fwd[0] / n, -fwd[2] / n));   // panel +z toward the head
}
void step_layout(int dir) {
    const std::string cur = layout_opt();
    int i = 0;
    for (int j = 0; j < 3; j++)
        if (cur == kLayouts[j]) i = j;
    i = ((i + dir) % 3 + 3) % 3;
    opt::set("views.layout", kLayouts[i]);
    if (std::string(kLayouts[i]) == "room" && opt::num("views.room_set", 0) == 0 && g_f.head_valid) {
        place_room();
        opt::set("views.room_set", 1);
    }
}

void update(const UiFrame& f) {
    g_f = f;
    refresh_hidden();   // options can change from the menu or the Mac (options_set)
    if (f.body_poses && f.nbody > 0) g_poses.assign(f.body_poses, f.body_poses + 7 * f.nbody);
    if (f.pose_seq != g_last_seq && f.body_poses) {
        g_first_shown[f.pose_seq] = f.display_ms;
        g_last_seq = f.pose_seq;
        while (g_first_shown.size() > 600) g_first_shown.erase(g_first_shown.begin());
    }
    if (menu::is_open()) return;
    for (int i = 0; i < 2; i++) {
        const UiHand& h = f.hand[i];
        const int sx = h.stick[0] > 0.8f ? 1 : (h.stick[0] < -0.8f ? -1 : 0);
        const int sy = h.stick[1] > 0.8f ? 1 : (h.stick[1] < -0.8f ? -1 : 0);
        if (i == 1 && sx && sx != g_stick_was[i][0]) cycle_views(sx);
        if (i == 1 && sy && sy != g_stick_was[i][1]) step_list("views.size", kSizes, 7, 0.20f, sy);
        if (i == 0 && sx && sx != g_stick_was[i][0]) step_layout(sx);
        g_stick_was[i][0] = sx, g_stick_was[i][1] = sy;
    }
}

void offscreen(const DrawSceneFn& draw) {
    if (g_cams.empty() || g_poses.empty()) return;
    if (!streamed()) {
        std::vector<int> on;
        for (size_t i = 0; i < g_cams.size(); i++)
            if (enabled(g_cams[i]) || g_dump) on.push_back((int)i);
        if (g_dump) {
            for (int i : on) render_cam(g_cams[i], draw);
        } else if (!on.empty()) {
            g_next = (g_next + 1) % (int)on.size();
            render_cam(g_cams[on[g_next]], draw);
        }
    }
    if (g_dump) {
        for (auto& c : g_cams) write_dump(c);
        char b[160];
        snprintf(b, sizeof b, "{\"type\":\"views_dump\",\"tag\":\"%s\",\"seq\":%u,\"source\":\"%s\"}", g_dump_tag.c_str(),
                 g_f.pose_seq, streamed() ? "policy" : "headset");
        if (g_host.send) g_host.send(b);
        g_dump = false;
    }
}

// "FCIM", u32 seq, u8 cam, u8 format (1 JPEG), u16 w, u16 h, bytes
bool take_image(const std::string& m) {
    if (m.size() < 14) return true;
    uint32_t seq;
    uint16_t w, h;
    memcpy(&seq, m.data() + 4, 4);
    const int cam = (uint8_t)m[8];
    memcpy(&w, m.data() + 10, 2);
    memcpy(&h, m.data() + 12, 2);
    if (cam >= (int)g_cams.size() || m[9] != 1) return true;
    AImageDecoder* dec = nullptr;
    if (AImageDecoder_createFromBuffer(m.data() + 14, m.size() - 14, &dec) != ANDROID_IMAGE_DECODER_SUCCESS) return true;
    AImageDecoder_setAndroidBitmapFormat(dec, ANDROID_BITMAP_FORMAT_RGBA_8888);
    const AImageDecoderHeaderInfo* info = AImageDecoder_getHeaderInfo(dec);
    const int iw = AImageDecoderHeaderInfo_getWidth(info), ih = AImageDecoderHeaderInfo_getHeight(info);
    const size_t stride = AImageDecoder_getMinimumStride(dec);
    std::vector<uint8_t> buf(stride * ih);
    const int r = AImageDecoder_decodeImage(dec, buf.data(), stride, buf.size());
    AImageDecoder_delete(dec);
    if (r != ANDROID_IMAGE_DECODER_SUCCESS) return true;
    Cam& c = g_cams[cam];
    c.stream_rgba.resize((size_t)iw * ih * 4);
    for (int y = 0; y < ih; y++) memcpy(&c.stream_rgba[(size_t)y * iw * 4], &buf[y * stride], (size_t)iw * 4);
    if (!c.stream_tex) glGenTextures(1, &c.stream_tex);
    glBindTexture(GL_TEXTURE_2D, c.stream_tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    // a JPEG holds display (sRGB) values: decode to linear on sampling, the swapchain encodes again
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, iw, ih, 0, GL_RGBA, GL_UNSIGNED_BYTE, c.stream_rgba.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    c.stream_w = iw, c.stream_h = ih, c.stream_seq = seq;
    c.stream_have = true;
    c.stream_reported = false;
    return true;
}

bool message(const std::string& m) {
    if (m.size() >= 4 && memcmp(m.data(), "FCIM", 4) == 0) return take_image(m);
    if (m.find("\"views_dump\"") != std::string::npos && m.find("\"type\"") != std::string::npos) {
        g_dump = true;
        const size_t t = m.find("\"tag\"");
        g_dump_tag.clear();
        if (t != std::string::npos) {
            size_t a = m.find('"', m.find(':', t) + 1), b = a == std::string::npos ? a : m.find('"', a + 1);
            if (b != std::string::npos) g_dump_tag = m.substr(a + 1, b - a - 1);
        }
        return true;
    }
    return false;
}

bool hides_body(int b) { return b >= 0 && b < (int)g_hidden.size() && g_hidden[b]; }

std::string onoff(const std::string& key, double def = 1) { return opt::num(key, def) != 0 ? "on" : "off"; }

void init(const OverlayHost& h) {
    g_host = h;
    load_meta(h.files_dir);
    refresh_hidden();
    const int p = menu::page("Camera views");
    menu::link(menu::kRoot, "Camera views", p, 10, "views");
    for (const char* n : {"high", "left_wrist", "right_wrist"}) {
        const std::string key = std::string("view.") + n;
        menu::toggle(p, label(n), [key] { return opt::num(key, 1) != 0; }, [key](bool v) { opt::set(key, v ? 1 : 0); }, 1,
                     "camera");
    }
    menu::choice(p, "Layout", [] {
        const std::string l = layout_opt();
        return l == "cell" ? std::string("near the cell") : l == "wrist" ? std::string("on left wrist") : std::string("fixed in room");
    }, step_layout, 2, "layout");
    menu::choice(p, "Size", [] { char b[32]; snprintf(b, sizeof b, "%.0f cm", size_opt() * 100); return std::string(b); },
                 [](int d) { step_list("views.size", kSizes, 7, 0.20f, d); }, 3, "size");
    menu::choice(p, "Distance", [] { char b[32]; snprintf(b, sizeof b, "+%.0f cm", dist_opt() * 100); return std::string(b); },
                 [](int d) { step_list("views.distance", kDists, 7, 0.25f, d); }, 4, "distance");
    menu::choice(p, "Crop", [] { return std::string(policy_crop() ? "policy 224 px" : "full sensor"); },
                 [](int) { opt::set("views.crop", policy_crop() ? "full" : "policy"); }, 5, "crop");
    menu::choice(p, "Source", [] { return std::string(streamed() ? "policy-exact (Mac)" : "headset render"); },
                 [](int) { opt::set("views.source", streamed() ? "headset" : "policy"); }, 6, "source");
    menu::action(p, "Place panels here (room layout)", [] {
        place_room();
        opt::set("views.room_set", 1);
        opt::set("views.layout", "room");
    }, 7, "place");
    if (!g_groups.empty()) {
        const int pp = menu::page("Cell parts");
        menu::link(menu::kRoot, "Cell parts shown", pp, 11, "parts");
        for (const std::string& g : g_groups) {
            if (g == "cell" || g.rfind("wrist_lens", 0) == 0) continue;
            const std::string key = "hide." + g;
            const double def = g == "floor" ? 1 : 0;
            menu::toggle(pp, g, [key, def] { return opt::num(key, def) == 0; },
                         [key](bool v) { opt::set(key, v ? 0 : 1); refresh_hidden(); });
        }
    }
}

Overlay kViews = {"views", init, message, update, offscreen, draw, nullptr, nullptr, hides_body};
OverlayRegistrar reg(&kViews);
}  // namespace

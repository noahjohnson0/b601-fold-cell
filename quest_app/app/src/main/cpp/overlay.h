// Overlays: things the app draws and handles itself, on top of the cell the Mac streams (the options
// menu, the camera panels, the assembly guide). Each is one .cpp file that registers an Overlay at
// static-init time; main.cpp drives them all through the overlay_* calls below and knows none of
// them by name. CMakeLists.txt compiles every .cpp in this directory, so a new overlay needs no
// edit anywhere else.
//
//     static Overlay kMine = {"mine", init, message, update, offscreen, draw};   // any may be nullptr
//     static OverlayRegistrar reg(&kMine);
//
// A module adds its menu entries from its init() with menu.h (menu::page, menu::action, ...), and
// keeps its settings in the shared options file with opt::get/opt::set (options.json in the app's
// external files dir, flat keys, saved on change, so they persist between sessions).
#pragma once

#include <GLES3/gl3.h>

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// Per-frame input, all poses in the app's stage space (OpenXR, y up, metres), quaternions xyzw.
struct UiHand {
    bool valid = false;
    float aim_p[3] = {0, 0, 0}, aim_q[4] = {0, 0, 0, 1};    // pointing ray: origin, looks along local -z
    float grip_p[3] = {0, 0, 0}, grip_q[4] = {0, 0, 0, 1};
    float trigger = 0, squeeze = 0, stick[2] = {0, 0};
    bool menu = false, primary = false, secondary = false, stick_click = false;
};

struct UiFrame {
    double now_ms = 0;
    bool head_valid = false;
    float head_p[3] = {0, 0, 0}, head_q[4] = {0, 0, 0, 1};
    UiHand hand[2];               // 0 left, 1 right
    const float* body_poses = nullptr;  // the scene's bodies, 7 floats each (x y z qx qy qz qw), scene.bin order
    int nbody = 0;
    uint32_t pose_seq = 0;        // the Mac's seq of the pose packet those came from
    double display_ms = -1;       // this frame's predicted display time, CLOCK_MONOTONIC ms (-1 unknown)
};

// Draws the streamed cell from any viewpoint (used for camera views). `hide`, when given, has one
// entry per body: nonzero skips that body.
using DrawSceneFn = std::function<void(const float* PV, const float* eye_pos, const uint8_t* hide)>;

struct OverlayHost {
    const char* files_dir = nullptr;                       // the app's external files dir
    std::function<void(const std::string&)> send;          // one datagram to the Mac
};

struct Overlay {
    const char* name;
    void (*init)(const OverlayHost&);
    bool (*message)(const std::string& m);   // true if it consumed the datagram
    void (*update)(const UiFrame&);          // once per frame, before rendering
    void (*offscreen)(const DrawSceneFn&);   // render-to-texture work, outside the eye passes
    void (*draw)(const float* PV, const float* eye_pos);   // per eye, after the cell
    // optional (leave out of the initializer for null)
    bool (*captures_input)();     // true while it owns the controllers (the open menu)
    bool (*wants_frame)();        // true when it has something to draw with no cell streaming
    bool (*hides_body)(int body); // true to leave that cell body out of the scene
};

void overlay_register(Overlay* o);
struct OverlayRegistrar {
    explicit OverlayRegistrar(Overlay* o) { overlay_register(o); }
};

// -- what main.cpp calls -----------------------------------------------------------------------------
void overlay_init(const OverlayHost& host);
bool overlay_message(const std::string& m);
void overlay_update(const UiFrame& f);
void overlay_offscreen(const DrawSceneFn& draw_scene);
void overlay_draw(const float* PV, const float* eye_pos);
bool overlay_wants_frame();     // something to draw even with no cell streaming (the menu)
bool overlay_captures_input();  // the menu is open: the Mac should not drive the arms from this input
bool overlay_body_hidden(int body);

// -- shared options (options.json) ---------------------------------------------------------------------
namespace opt {
double num(const std::string& key, double def);
std::string str(const std::string& key, const std::string& def);
void set(const std::string& key, double v);
void set(const std::string& key, const std::string& v);
// every option as one flat JSON object (sent to the Mac on change, so it can follow them)
std::string json();
}  // namespace opt

// -- small drawing kit shared by overlays ----------------------------------------------------------------
namespace ui {
// column-major 4x4 helpers
void mat_mul(float* o, const float* a, const float* b);
void mat_pose(float* m, const float* p, const float* q);    // rigid pose -> matrix
void mat_scale_cols(float* m, float sx, float sy, float sz);
void quat_rotate(const float* q, const float* v, float* out);
void quat_mul(const float* a, const float* b, float* out);
void quat_from_basis(const float* x, const float* y, const float* z, float* q);  // columns of a rotation
// Billboard: a rotation whose -z points from `at` toward `eye` projected on the horizontal (yaw only)
// plus `tilt` radians about the panel's x. y stays up.
void face_toward(const float* at, const float* eye, float tilt, float* q);
// A textured quad, centre/rotation `p`/`q`, `w` x `h` metres, in the panel's x/y plane, normal +z.
// `nearest` samples texels unfiltered (policy-resolution views); `gl_rows`: the texture's first row is
// its bottom (a framebuffer), not its top (a Canvas).
void draw_quad(const float* PV, const float* p, const float* q, float w, float h, GLuint tex, float alpha = 1.0f,
               bool nearest = false, bool gl_rows = false);
void draw_line(const float* PV, const float* a, const float* b, const float* rgba);
void draw_dot(const float* PV, const float* p, float size_px, const float* rgba);
// Ray from pose (p, q) along its -z against the quad (centre, rotation, w x h). On a hit gives the
// distance and the hit in panel uv (0..1, v down from the top edge).
bool ray_quad(const float* p, const float* q, const float* c, const float* cq, float w, float h, float& dist,
              float& u, float& v);
}  // namespace ui

// -- a CPU canvas for panels with text (the menu, labels) -------------------------------------------------
struct Canvas {
    int w = 0, h = 0;
    std::vector<uint8_t> px;   // RGBA, row 0 at the top
    GLuint tex = 0;
    void resize(int w_, int h_);
    void clear(uint32_t rgba);
    void rect(int x, int y, int w, int h, uint32_t rgba, int radius = 0);
    int text(int x, int y, const std::string& s, uint32_t rgba, float scale = 1.0f);   // y = line top; returns width
    int text_width(const std::string& s, float scale = 1.0f) const;
    void icon(int x, int y, const char* name, uint32_t rgba, int px);   // a menu_icons.h icon, px a side
    static int line_height(float scale = 1.0f);
    void upload();
};

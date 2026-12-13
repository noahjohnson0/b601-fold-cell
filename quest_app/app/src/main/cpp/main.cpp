// fold-cell teleop: native Quest 3 client.
//
// Passthrough only (nothing is drawn). Each frame it reads both controllers through OpenXR (grip pose,
// analog trigger and squeeze, thumbstick, buttons) and sends the Mac one UDP datagram holding the same
// JSON frame the WebXR page sends, so foldcell/teleop/quest.py parses both alike. The Mac answers on the
// same socket with pings (clock offset) and haptic requests.
//
// Finding the Mac: it broadcasts {"type":"beacon","port":N} on UDP 8445 and the app sends to whoever
// beaconed last. <external files dir>/server.txt ("ip" or "ip:port") pins an address instead, for
// networks that drop broadcasts; scripts/quest_app.py writes it over adb.
//
// Poses are located at the current time (XR_KHR_convert_timespec_time), not the predicted display time:
// a robot wants where the hand is, not where the compositor guesses it will be in two frames.
//
// Latency chain (foldcell/teleop/latency.py): each frame carries t0, the CLOCK_MONOTONIC instant (ms) that
// was converted to the XrTime its poses were located at, and t, the send time. Each pose packet carries
// the Mac's packet seq; the first frame that draws a new packet sends {"type":"shown","id",
// "t6": receive ms, "t7": that frame's predictedDisplayTime as CLOCK_MONOTONIC ms}. All headset times are
// on the clock the pongs report, so the Mac maps them with its ping offset.
//
// The simulated cell is drawn over passthrough (foldcell/teleop/headset_scene.py): meshes come once from
// <external files dir>/scene.bin, body poses arrive as binary "FCPS" datagrams from the Mac, and a
// deforming cloth as "FCCL" datagrams (a quantised vertex grid; the app triangulates and shades it).

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <android/log.h>
#include <android_native_app_glue.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <jni.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "overlay.h"  // the menu, camera panels and other overlays (overlay.h)

#define XR_USE_PLATFORM_ANDROID
#define XR_USE_GRAPHICS_API_OPENGL_ES
#define XR_USE_TIMESPEC
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include "assembly.h"

#define LOG(...) __android_log_print(ANDROID_LOG_INFO, "foldcell", __VA_ARGS__)
#define CHECK(x)                                                              \
    do {                                                                      \
        XrResult r_ = (x);                                                    \
        if (XR_FAILED(r_)) {                                                  \
            LOG("%s failed: %d (line %d)", #x, (int)r_, __LINE__);            \
            return false;                                                     \
        }                                                                     \
    } while (0)

static constexpr int kDefaultUdpPort = 8444;
static constexpr int kBeaconPort = 8445;

static double now_ms() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

// -- tiny JSON readers for the few messages the Mac sends ------------------------------------------
static bool json_find(const std::string& s, const char* key, size_t& pos) {
    std::string k = std::string("\"") + key + "\"";
    size_t p = s.find(k);
    if (p == std::string::npos) return false;
    p = s.find(':', p + k.size());
    if (p == std::string::npos) return false;
    pos = p + 1;
    while (pos < s.size() && s[pos] == ' ') pos++;
    return pos < s.size();
}

static std::string json_str(const std::string& s, const char* key) {
    size_t p;
    if (!json_find(s, key, p) || s[p] != '"') return "";
    size_t e = s.find('"', p + 1);
    return e == std::string::npos ? "" : s.substr(p + 1, e - p - 1);
}

static double json_num(const std::string& s, const char* key, double def) {
    size_t p;
    if (!json_find(s, key, p)) return def;
    return strtod(s.c_str() + p, nullptr);
}

// -- network ----------------------------------------------------------------------------------------
struct Net {
    int sock = -1, beacon = -1;
    sockaddr_in target{};
    bool have_target = false, pinned = false;

    void open() {
        sock = socket(AF_INET, SOCK_DGRAM, 0);
        fcntl(sock, F_SETFL, O_NONBLOCK);
        beacon = socket(AF_INET, SOCK_DGRAM, 0);
        int one = 1;
        setsockopt(beacon, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        setsockopt(beacon, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(kBeaconPort);
        a.sin_addr.s_addr = INADDR_ANY;
        if (bind(beacon, (sockaddr*)&a, sizeof a) != 0) LOG("beacon bind failed");
        fcntl(beacon, F_SETFL, O_NONBLOCK);
    }

    bool set_target(const std::string& ip, int port) {
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(port);
        if (inet_pton(AF_INET, ip.c_str(), &a.sin_addr) != 1) return false;
        target = a;
        have_target = true;
        LOG("sending to %s:%d", ip.c_str(), port);
        return true;
    }

    void read_pin(const char* dir) {
        if (!dir) return;
        std::string path = std::string(dir) + "/server.txt";
        FILE* f = fopen(path.c_str(), "r");
        if (!f) return;
        char line[128] = {0};
        if (fgets(line, sizeof line, f)) {
            std::string s(line);
            while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
            int port = kDefaultUdpPort;
            size_t c = s.find(':');
            if (c != std::string::npos) {
                port = atoi(s.c_str() + c + 1);
                s = s.substr(0, c);
            }
            pinned = set_target(s, port);
        }
        fclose(f);
    }

    void poll_beacon() {
        char buf[512];
        sockaddr_in from{};
        socklen_t fl = sizeof from;
        ssize_t n;
        while ((n = recvfrom(beacon, buf, sizeof buf - 1, 0, (sockaddr*)&from, &fl)) > 0) {
            if (pinned) continue;
            std::string s(buf, n);
            if (json_str(s, "type") != "beacon") continue;
            int port = (int)json_num(s, "port", kDefaultUdpPort);
            if (!have_target || target.sin_addr.s_addr != from.sin_addr.s_addr || ntohs(target.sin_port) != port) {
                char ip[INET_ADDRSTRLEN];
                inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip);
                set_target(ip, port);
            }
            fl = sizeof from;
        }
    }

    void send(const std::string& s) {
        if (have_target) sendto(sock, s.data(), s.size(), 0, (sockaddr*)&target, sizeof target);
    }

    bool receive(std::string& out) {
        static char buf[65536];
        ssize_t n = ::recv(sock, buf, sizeof buf, 0);
        if (n <= 0) return false;
        out.assign(buf, n);
        return true;
    }
};

// -- OpenXR -----------------------------------------------------------------------------------------
struct Xr {
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId system = XR_NULL_SYSTEM_ID;
    XrSession session = XR_NULL_HANDLE;
    XrSpace stage = XR_NULL_HANDLE, view = XR_NULL_HANDLE;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    bool running = false;

    XrActionSet set = XR_NULL_HANDLE;
    XrPath hand[2] = {XR_NULL_PATH, XR_NULL_PATH};
    XrAction grip = XR_NULL_HANDLE, trigger = XR_NULL_HANDLE, squeeze = XR_NULL_HANDLE, stick = XR_NULL_HANDLE;
    XrAction primary = XR_NULL_HANDLE, secondary = XR_NULL_HANDLE, stick_click = XR_NULL_HANDLE;
    XrAction haptic = XR_NULL_HANDLE;
    XrSpace grip_space[2] = {XR_NULL_HANDLE, XR_NULL_HANDLE};
    // overlays: the pointing ray and the left menu button (the right one belongs to the system)
    XrAction aim = XR_NULL_HANDLE, menu = XR_NULL_HANDLE;
    XrSpace aim_space[2] = {XR_NULL_HANDLE, XR_NULL_HANDLE};

    XrPassthroughFB passthrough = XR_NULL_HANDLE;
    XrPassthroughLayerFB pt_layer = XR_NULL_HANDLE;

    bool has_refresh = false, has_timespec = false;
    PFN_xrConvertTimespecTimeToTimeKHR to_xr_time = nullptr;
    PFN_xrConvertTimeToTimespecTimeKHR to_timespec = nullptr;
    int64_t xr_minus_mono_ns = 0;  // XrTime - CLOCK_MONOTONIC, from the last forward conversion
    bool have_offset = false;

    struct Eye {
        XrSwapchain sc = XR_NULL_HANDLE;
        int w = 0, h = 0;
        std::vector<XrSwapchainImageOpenGLESKHR> imgs;
        GLuint depth = 0;
    } eye[2];
    GLuint fbo = 0;

    EGLDisplay egl_display = EGL_NO_DISPLAY;
    EGLContext egl_context = EGL_NO_CONTEXT;
    EGLSurface egl_surface = EGL_NO_SURFACE;
    EGLConfig egl_config = nullptr;
};

template <typename F>
static F proc(XrInstance inst, const char* name) {
    PFN_xrVoidFunction f = nullptr;
    xrGetInstanceProcAddr(inst, name, &f);
    return reinterpret_cast<F>(f);
}

static bool has_ext(const char* name, XrExtensionProperties* props, uint32_t n) {
    for (uint32_t i = 0; i < n; i++)
        if (strcmp(props[i].extensionName, name) == 0) return true;
    return false;
}

static bool init_egl(Xr& xr) {
    xr.egl_display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (!eglInitialize(xr.egl_display, nullptr, nullptr)) return false;
    const EGLint attrs[] = {EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
                            EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT_KHR, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                            EGL_NONE};
    EGLint n = 0;
    if (!eglChooseConfig(xr.egl_display, attrs, &xr.egl_config, 1, &n) || n < 1) return false;
    const EGLint ctx[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    xr.egl_context = eglCreateContext(xr.egl_display, xr.egl_config, EGL_NO_CONTEXT, ctx);
    const EGLint pb[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
    xr.egl_surface = eglCreatePbufferSurface(xr.egl_display, xr.egl_config, pb);
    return xr.egl_context != EGL_NO_CONTEXT &&
           eglMakeCurrent(xr.egl_display, xr.egl_surface, xr.egl_surface, xr.egl_context);
}

static XrPath path(Xr& xr, const char* s) {
    XrPath p = XR_NULL_PATH;
    xrStringToPath(xr.instance, s, &p);
    return p;
}

static bool make_action(Xr& xr, const char* name, XrActionType type, XrAction& out) {
    XrActionCreateInfo ai{XR_TYPE_ACTION_CREATE_INFO};
    ai.actionType = type;
    strncpy(ai.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
    strncpy(ai.localizedActionName, name, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
    ai.countSubactionPaths = 2;
    ai.subactionPaths = xr.hand;
    CHECK(xrCreateAction(xr.set, &ai, &out));
    return true;
}

static bool init_actions(Xr& xr) {
    XrActionSetCreateInfo si{XR_TYPE_ACTION_SET_CREATE_INFO};
    strcpy(si.actionSetName, "teleop");
    strcpy(si.localizedActionSetName, "Teleop");
    CHECK(xrCreateActionSet(xr.instance, &si, &xr.set));
    xr.hand[0] = path(xr, "/user/hand/left");
    xr.hand[1] = path(xr, "/user/hand/right");
    if (!make_action(xr, "grip_pose", XR_ACTION_TYPE_POSE_INPUT, xr.grip)) return false;
    if (!make_action(xr, "trigger", XR_ACTION_TYPE_FLOAT_INPUT, xr.trigger)) return false;
    if (!make_action(xr, "squeeze", XR_ACTION_TYPE_FLOAT_INPUT, xr.squeeze)) return false;
    if (!make_action(xr, "stick", XR_ACTION_TYPE_VECTOR2F_INPUT, xr.stick)) return false;
    if (!make_action(xr, "primary", XR_ACTION_TYPE_BOOLEAN_INPUT, xr.primary)) return false;
    if (!make_action(xr, "secondary", XR_ACTION_TYPE_BOOLEAN_INPUT, xr.secondary)) return false;
    if (!make_action(xr, "stick_click", XR_ACTION_TYPE_BOOLEAN_INPUT, xr.stick_click)) return false;
    if (!make_action(xr, "haptic", XR_ACTION_TYPE_VIBRATION_OUTPUT, xr.haptic)) return false;
    if (!make_action(xr, "aim_pose", XR_ACTION_TYPE_POSE_INPUT, xr.aim)) return false;
    if (!make_action(xr, "menu", XR_ACTION_TYPE_BOOLEAN_INPUT, xr.menu)) return false;

    struct B { XrAction a; const char* p; };
    const B binds[] = {
        {xr.grip, "/user/hand/left/input/grip/pose"},       {xr.grip, "/user/hand/right/input/grip/pose"},
        {xr.trigger, "/user/hand/left/input/trigger/value"}, {xr.trigger, "/user/hand/right/input/trigger/value"},
        {xr.squeeze, "/user/hand/left/input/squeeze/value"}, {xr.squeeze, "/user/hand/right/input/squeeze/value"},
        {xr.stick, "/user/hand/left/input/thumbstick"},      {xr.stick, "/user/hand/right/input/thumbstick"},
        {xr.primary, "/user/hand/left/input/x/click"},       {xr.primary, "/user/hand/right/input/a/click"},
        {xr.secondary, "/user/hand/left/input/y/click"},     {xr.secondary, "/user/hand/right/input/b/click"},
        {xr.stick_click, "/user/hand/left/input/thumbstick/click"},
        {xr.stick_click, "/user/hand/right/input/thumbstick/click"},
        {xr.haptic, "/user/hand/left/output/haptic"},        {xr.haptic, "/user/hand/right/output/haptic"},
        {xr.aim, "/user/hand/left/input/aim/pose"},          {xr.aim, "/user/hand/right/input/aim/pose"},
        {xr.menu, "/user/hand/left/input/menu/click"},
    };
    XrActionSuggestedBinding sb[sizeof binds / sizeof binds[0]];
    for (size_t i = 0; i < sizeof binds / sizeof binds[0]; i++) sb[i] = {binds[i].a, path(xr, binds[i].p)};
    XrInteractionProfileSuggestedBinding ps{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    ps.interactionProfile = path(xr, "/interaction_profiles/oculus/touch_controller");
    ps.suggestedBindings = sb;
    ps.countSuggestedBindings = sizeof sb / sizeof sb[0];
    CHECK(xrSuggestInteractionProfileBindings(xr.instance, &ps));

    XrSessionActionSetsAttachInfo at{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    at.countActionSets = 1;
    at.actionSets = &xr.set;
    CHECK(xrAttachSessionActionSets(xr.session, &at));
    for (int i = 0; i < 2; i++) {
        XrActionSpaceCreateInfo sci{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        sci.action = xr.grip;
        sci.subactionPath = xr.hand[i];
        sci.poseInActionSpace.orientation.w = 1;
        CHECK(xrCreateActionSpace(xr.session, &sci, &xr.grip_space[i]));
        sci.action = xr.aim;
        CHECK(xrCreateActionSpace(xr.session, &sci, &xr.aim_space[i]));
    }
    return true;
}

static bool init_swapchains(Xr& xr);

static bool init_xr(android_app* app, Xr& xr) {
    auto init_loader = proc<PFN_xrInitializeLoaderKHR>(XR_NULL_HANDLE, "xrInitializeLoaderKHR");
    if (!init_loader) { LOG("no xrInitializeLoaderKHR"); return false; }
    XrLoaderInitInfoAndroidKHR li{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
    li.applicationVM = app->activity->vm;
    li.applicationContext = app->activity->clazz;
    CHECK(init_loader((const XrLoaderInitInfoBaseHeaderKHR*)&li));

    uint32_t n = 0;
    CHECK(xrEnumerateInstanceExtensionProperties(nullptr, 0, &n, nullptr));
    auto* props = new XrExtensionProperties[n];
    for (uint32_t i = 0; i < n; i++) props[i] = {XR_TYPE_EXTENSION_PROPERTIES};
    CHECK(xrEnumerateInstanceExtensionProperties(nullptr, n, &n, props));
    const char* exts[16];
    uint32_t ne = 0;
    for (const char* e : {XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME, XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME,
                          XR_FB_PASSTHROUGH_EXTENSION_NAME}) {
        if (!has_ext(e, props, n)) { LOG("missing extension %s", e); delete[] props; return false; }
        exts[ne++] = e;
    }
    xr.has_refresh = has_ext(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME, props, n);
    xr.has_timespec = has_ext(XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME, props, n);
    if (xr.has_refresh) exts[ne++] = XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME;
    if (xr.has_timespec) exts[ne++] = XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME;
    int nwant = 0;
    const char* const* want = asm_wanted_extensions(&nwant);  // spatial anchors for the assembly guide
    for (int i = 0; i < nwant && ne < 16; i++)
        if (has_ext(want[i], props, n)) exts[ne++] = want[i], asm_extension_enabled(want[i]);
    delete[] props;

    XrInstanceCreateInfoAndroidKHR ia{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
    ia.applicationVM = app->activity->vm;
    ia.applicationActivity = app->activity->clazz;
    XrInstanceCreateInfo ci{XR_TYPE_INSTANCE_CREATE_INFO};
    ci.next = &ia;
    strcpy(ci.applicationInfo.applicationName, "fold-cell teleop");
    ci.applicationInfo.applicationVersion = 1;
    ci.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    ci.enabledExtensionCount = ne;
    ci.enabledExtensionNames = exts;
    CHECK(xrCreateInstance(&ci, &xr.instance));
    if (xr.has_timespec) {
        xr.to_xr_time = proc<PFN_xrConvertTimespecTimeToTimeKHR>(xr.instance, "xrConvertTimespecTimeToTimeKHR");
        xr.to_timespec = proc<PFN_xrConvertTimeToTimespecTimeKHR>(xr.instance, "xrConvertTimeToTimespecTimeKHR");
    }

    XrSystemGetInfo sg{XR_TYPE_SYSTEM_GET_INFO};
    sg.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    CHECK(xrGetSystem(xr.instance, &sg, &xr.system));

    auto gl_req = proc<PFN_xrGetOpenGLESGraphicsRequirementsKHR>(xr.instance, "xrGetOpenGLESGraphicsRequirementsKHR");
    XrGraphicsRequirementsOpenGLESKHR req{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
    CHECK(gl_req(xr.instance, xr.system, &req));
    if (!init_egl(xr)) { LOG("EGL setup failed"); return false; }

    XrGraphicsBindingOpenGLESAndroidKHR gb{XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
    gb.display = xr.egl_display;
    gb.config = xr.egl_config;
    gb.context = xr.egl_context;
    XrSessionCreateInfo sci{XR_TYPE_SESSION_CREATE_INFO};
    sci.next = &gb;
    sci.systemId = xr.system;
    CHECK(xrCreateSession(xr.instance, &sci, &xr.session));

    XrReferenceSpaceCreateInfo rs{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    rs.poseInReferenceSpace.orientation.w = 1;
    rs.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;  // the guardian's floor: survives recentering
    if (XR_FAILED(xrCreateReferenceSpace(xr.session, &rs, &xr.stage))) {
        LOG("no STAGE space, using LOCAL");
        rs.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
        CHECK(xrCreateReferenceSpace(xr.session, &rs, &xr.stage));
    }
    rs.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    CHECK(xrCreateReferenceSpace(xr.session, &rs, &xr.view));

    if (!init_actions(xr)) return false;

    auto create_pt = proc<PFN_xrCreatePassthroughFB>(xr.instance, "xrCreatePassthroughFB");
    auto create_layer = proc<PFN_xrCreatePassthroughLayerFB>(xr.instance, "xrCreatePassthroughLayerFB");
    XrPassthroughCreateInfoFB pci{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
    pci.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
    CHECK(create_pt(xr.session, &pci, &xr.passthrough));
    XrPassthroughLayerCreateInfoFB lci{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
    lci.passthrough = xr.passthrough;
    lci.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
    lci.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
    CHECK(create_layer(xr.session, &lci, &xr.pt_layer));
    if (!init_swapchains(xr)) return false;
    LOG("OpenXR ready (refresh-rate ext %d, timespec ext %d)", xr.has_refresh, xr.has_timespec);
    return true;
}

static void request_max_refresh(Xr& xr) {
    if (!xr.has_refresh) return;
    auto enumerate = proc<PFN_xrEnumerateDisplayRefreshRatesFB>(xr.instance, "xrEnumerateDisplayRefreshRatesFB");
    auto request = proc<PFN_xrRequestDisplayRefreshRateFB>(xr.instance, "xrRequestDisplayRefreshRateFB");
    uint32_t n = 0;
    if (XR_FAILED(enumerate(xr.session, 0, &n, nullptr)) || n == 0) return;
    float rates[16];
    n = n > 16 ? 16 : n;
    enumerate(xr.session, n, &n, rates);
    float best = 0;  // highest standard rate; Quest 3 also lists odd ones (207 Hz seen) that it can't hold
    for (uint32_t i = 0; i < n; i++)
        if (rates[i] <= 120.5f && rates[i] > best) best = rates[i];
    if (best == 0) return;
    if (XR_SUCCEEDED(request(xr.session, best))) LOG("display at %.0f Hz", best);
}

// -- the cell, drawn over passthrough ---------------------------------------------------------------
struct Scene {
    std::vector<GLuint> vbo;
    std::vector<GLsizei> count;
    std::vector<float> poses;  // 7 per body: x y z qx qy qz qw, stage space
    double pose_ms = -1e9;     // when the latest pose packet arrived (latency t6)
    uint32_t pose_seq = 0;     // the Mac's seq of that packet
    GLuint prog = 0;
    GLint u_mvp = -1, u_model = -1;
    // cloth: latest vertex grid in stage space
    int cnx = 0, cny = 0;
    std::vector<float> cpos;  // 3 per vertex
    float crgb[3] = {0.55f, 0.75f, 0.95f};
    double cloth_ms = -1e9;
    GLuint cvbo = 0, cibo = 0;
    int cidx_n = 0, cidx_nx = 0, cidx_ny = 0;
    std::vector<float> cverts;  // 9 per vertex (pos, normal, u, v, side), rebuilt each frame
    std::vector<float> cfine;   // the grid upsampled 2x, 3 per vertex
    GLuint cprog = 0;
    GLint cu_mvp = -1, cu_eye = -1, cu_rgb = -1;
};

// column-major 4x4
static void mat_mul(float* o, const float* a, const float* b) {
    float r[16];
    for (int c = 0; c < 4; c++)
        for (int rr = 0; rr < 4; rr++) {
            float v = 0;
            for (int k = 0; k < 4; k++) v += a[k * 4 + rr] * b[c * 4 + k];
            r[c * 4 + rr] = v;
        }
    memcpy(o, r, sizeof r);
}

static void mat_pose(float* m, const float* p, const float* q) {  // p xyz, q xyzw
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y + z * w);     m[2] = 2 * (x * z - y * w);     m[3] = 0;
    m[4] = 2 * (x * y - z * w);     m[5] = 1 - 2 * (x * x + z * z); m[6] = 2 * (y * z + x * w);     m[7] = 0;
    m[8] = 2 * (x * z + y * w);     m[9] = 2 * (y * z - x * w);     m[10] = 1 - 2 * (x * x + y * y); m[11] = 0;
    m[12] = p[0]; m[13] = p[1]; m[14] = p[2]; m[15] = 1;
}

static void mat_view(float* v, const XrPosef& eye) {  // inverse of the eye's rigid pose
    const float p[3] = {eye.position.x, eye.position.y, eye.position.z};
    const float q[4] = {eye.orientation.x, eye.orientation.y, eye.orientation.z, eye.orientation.w};
    float m[16];
    mat_pose(m, p, q);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) v[c * 4 + r] = m[r * 4 + c];
    for (int r = 0; r < 3; r++) v[12 + r] = -(v[r] * p[0] + v[4 + r] * p[1] + v[8 + r] * p[2]);
    v[3] = v[7] = v[11] = 0;
    v[15] = 1;
}

static void mat_proj(float* m, const XrFovf& fov, float n, float f) {
    const float l = tanf(fov.angleLeft), r = tanf(fov.angleRight), d = tanf(fov.angleDown), u = tanf(fov.angleUp);
    memset(m, 0, 16 * sizeof(float));
    m[0] = 2 / (r - l);
    m[5] = 2 / (u - d);
    m[8] = (r + l) / (r - l);
    m[9] = (u + d) / (u - d);
    m[10] = -(f + n) / (f - n);
    m[11] = -1;
    m[14] = -2 * f * n / (f - n);
}

static GLuint compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        LOG("shader: %s", log);
    }
    return s;
}

static bool load_scene(Scene& sc, const char* dir) {
    static const char* vs = R"(#version 300 es
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 nrm;
layout(location = 2) in vec3 col;
uniform mat4 mvp;
uniform mat4 model;
out vec3 v_col;
void main() {
    vec3 n = normalize(mat3(model) * nrm);
    float d = abs(dot(n, normalize(vec3(0.3, 1.0, 0.5))));  // two-sided: mesh winding is not trusted
    v_col = col * (0.4 + 0.6 * d);
    gl_Position = mvp * vec4(pos, 1.0);
})";
    static const char* fs = R"(#version 300 es
precision mediump float;
in vec3 v_col;
out vec4 o;
void main() { o = vec4(v_col, 1.0); })";
    sc.prog = glCreateProgram();
    glAttachShader(sc.prog, compile(GL_VERTEX_SHADER, vs));
    glAttachShader(sc.prog, compile(GL_FRAGMENT_SHADER, fs));
    glLinkProgram(sc.prog);
    sc.u_mvp = glGetUniformLocation(sc.prog, "mvp");
    sc.u_model = glGetUniformLocation(sc.prog, "model");

    if (!dir) return false;
    std::string path = std::string(dir) + "/scene.bin";
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { LOG("no %s: nothing to draw", path.c_str()); return false; }
    char magic[4];
    uint32_t ver = 0, nbody = 0;
    bool ok = fread(magic, 1, 4, f) == 4 && memcmp(magic, "FCSC", 4) == 0 && fread(&ver, 4, 1, f) == 1 &&
              ver == 1 && fread(&nbody, 4, 1, f) == 1 && nbody < 1024;
    std::vector<float> buf;
    for (uint32_t b = 0; ok && b < nbody; b++) {
        uint32_t nv = 0;
        ok = fread(&nv, 4, 1, f) == 1 && nv < (1u << 24);
        if (!ok) break;
        buf.resize((size_t)nv * 9);
        ok = fread(buf.data(), sizeof(float), buf.size(), f) == buf.size();
        GLuint vbo;
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, buf.size() * sizeof(float), buf.data(), GL_STATIC_DRAW);
        sc.vbo.push_back(vbo);
        sc.count.push_back((GLsizei)nv);
    }
    fclose(f);
    if (!ok) { LOG("scene.bin is malformed"); sc.vbo.clear(); sc.count.clear(); return false; }
    LOG("scene: %u bodies", nbody);
    return true;
}

static void take_poses(Scene& sc, const std::string& m) {
    if (m.size() < 12) return;
    uint32_t n;
    memcpy(&n, m.data() + 8, 4);
    if (n != sc.vbo.size() || m.size() < 12 + n * 28) return;
    sc.poses.resize(n * 7);
    memcpy(sc.poses.data(), m.data() + 12, n * 28);
    memcpy(&sc.pose_seq, m.data() + 4, 4);
    sc.pose_ms = now_ms();
}

static void take_cloth(Scene& sc, const std::string& m) {
    // b"FCCL", u32 seq, u16 nx, u16 ny, 3 f32 origin, f32 scale, 3 f32 rgb, nx*ny*3 int16
    const size_t head = 4 + 4 + 4 + 12 + 4 + 12;
    if (m.size() < head) return;
    uint16_t nx, ny;
    memcpy(&nx, m.data() + 8, 2);
    memcpy(&ny, m.data() + 10, 2);
    const size_t n = (size_t)nx * ny;
    if (nx < 2 || ny < 2 || m.size() < head + n * 6) return;
    // drawn upsampled 2x as a two-faced slab with an edge strip, indexed by uint16: keep it under 65536
    const size_t fine = (size_t)(2 * nx - 1) * (2 * ny - 1), ring = 2 * ((2 * nx - 2) + (2 * ny - 2));
    if (2 * fine + 2 * ring > 65535) return;
    float o[3], scale;
    memcpy(o, m.data() + 12, 12);
    memcpy(&scale, m.data() + 24, 4);
    memcpy(sc.crgb, m.data() + 28, 12);
    sc.cpos.resize(n * 3);
    const char* q = m.data() + head;
    for (size_t i = 0; i < n * 3; i++) {
        int16_t v;
        memcpy(&v, q + i * 2, 2);
        sc.cpos[i] = o[i % 3] + scale * v;
    }
    sc.cnx = nx;
    sc.cny = ny;
    sc.cloth_ms = now_ms();
}

// The cloth is drawn as terry towelling: a slab CLOTH_THICK thick (top, bottom and the edge strip),
// on the received grid upsampled 2x with the 4-point subdivision scheme (smooth folds from a coarse
// simulation), shaded per pixel by a procedural loop-pile surface with a flat woven hem.
static const float CLOTH_THICK = 0.005f;  // m, drawn; the particles collide at half this

static const char* CLOTH_VS = R"(#version 300 es
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 nrm;
layout(location = 2) in vec3 uvs;  // u, v across the cloth (0..1), side: +1 top, -1 bottom, 0 edge
uniform mat4 mvp;
out vec3 v_pos;
out vec3 v_nrm;
out vec3 v_uvs;
void main() {
    v_pos = pos;
    v_nrm = nrm;
    v_uvs = uvs;
    gl_Position = mvp * vec4(pos, 1.0);
})";

static const char* CLOTH_FS = R"(#version 300 es
precision highp float;
in vec3 v_pos;
in vec3 v_nrm;
in vec3 v_uvs;
uniform vec3 eye;
uniform vec3 rgb;
out vec4 o;
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float vnoise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
}
// loop pile: one loop per cell of a ~2.5 mm lattice, each jittered, sized and tilted at random
float pile(vec2 p) {
    vec2 c = floor(p);
    float best = 0.0;
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
            vec2 k = c + vec2(float(dx), float(dy));
            vec2 q = k + vec2(hash(k), hash(k + 17.0)) * 0.8 + 0.1;
            float r = 0.45 + 0.35 * hash(k + 5.0);
            float d = length(p - q) / r;
            best = max(best, 1.0 - smoothstep(0.35, 1.0, d));
        }
    return best;
}
void main() {
    vec2 uv = v_uvs.xy;
    float side = v_uvs.z;
    float edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));  // 0 at the hem, 0.5 at the centre
    float hem = 1.0 - smoothstep(0.035, 0.045, edge);                // 1 cm woven band round the edge
    vec2 p = uv * 120.0;                                             // 30 cm / 120 = 2.5 mm loops
    float loops = pile(p) * 0.75 + vnoise(p * 3.1) * 0.25;
    float fuzz = vnoise(p * 9.0);
    float along = (min(uv.x, 1.0 - uv.x) < min(uv.y, 1.0 - uv.y)) ? uv.y : uv.x;
    float weave = 0.5 + 0.5 * sin(along * 1800.0) * sin(edge * 900.0);  // flat twill-like hem
    float tex = mix(loops * 0.8 + fuzz * 0.2, 0.55 + 0.25 * weave, hem);
    if (side == 0.0) tex = 0.45 + 0.3 * fuzz;                        // the cut edge: dense, darker

    vec3 n = normalize(v_nrm);
    vec3 v = normalize(eye - v_pos);
    if (dot(n, v) < 0.0) n = -n;
    // bump from the pile: tilt the normal by the texture's screen-space slope
    vec3 dpx = dFdx(v_pos), dpy = dFdy(v_pos);
    float tx = dFdx(tex), ty = dFdy(tex);
    vec3 grad = (cross(dpy, n) * tx + cross(n, dpx) * ty) / max(dot(cross(dpx, dpy), n), 1e-9);
    n = normalize(n - 0.0012 * (1.0 - hem * 0.7) * grad);

    vec3 l1 = normalize(vec3(0.3, 1.0, 0.5)), l2 = normalize(vec3(-0.6, 0.5, -0.4));
    float wrap = 0.35;  // pile scatters light round the terminator: no hard shading edge
    float diff = max((dot(n, l1) + wrap) / (1.0 + wrap), 0.0) * 0.8 + max(dot(n, l2), 0.0) * 0.25;
    float sheen = pow(1.0 - abs(dot(n, v)), 3.0) * 0.35 * (1.0 - hem * 0.5);  // velvet rim of the loops
    float occ = mix(0.55, 1.0, tex);                                          // deep between loops
    vec3 base = rgb * mix(1.0, 0.85, hem);
    vec3 c = base * (0.28 + diff) * occ + sheen * mix(base, vec3(1.0), 0.5);
    o = vec4(c, 1.0);
})";

static void subdivide(const float* in, int nx, int ny, std::vector<float>& out) {
    // 4-point scheme along i, then along j: midpoints (-a + 9b + 9c - d) / 16, ends clamped
    const int mx = 2 * nx - 1, my = 2 * ny - 1;
    std::vector<float> rows((size_t)mx * ny * 3);
    auto P = [&](int i, int j, int k) { i = i < 0 ? 0 : (i >= nx ? nx - 1 : i); return in[(i * ny + j) * 3 + k]; };
    for (int i = 0; i < mx; i++)
        for (int j = 0; j < ny; j++)
            for (int k = 0; k < 3; k++) {
                const int a = i / 2;
                rows[(i * ny + j) * 3 + k] = (i & 1) ? (-P(a - 1, j, k) + 9 * P(a, j, k) + 9 * P(a + 1, j, k) - P(a + 2, j, k)) / 16
                                                     : P(a, j, k);
            }
    out.resize((size_t)mx * my * 3);
    auto R = [&](int i, int j, int k) { j = j < 0 ? 0 : (j >= ny ? ny - 1 : j); return rows[(i * ny + j) * 3 + k]; };
    for (int i = 0; i < mx; i++)
        for (int j = 0; j < my; j++)
            for (int k = 0; k < 3; k++) {
                const int b = j / 2;
                out[(i * my + j) * 3 + k] = (j & 1) ? (-R(i, b - 1, k) + 9 * R(i, b, k) + 9 * R(i, b + 1, k) - R(i, b + 2, k)) / 16
                                                     : R(i, b, k);
            }
}

static void init_cloth_shader(Scene& sc) {
    sc.cprog = glCreateProgram();
    glAttachShader(sc.cprog, compile(GL_VERTEX_SHADER, CLOTH_VS));
    glAttachShader(sc.cprog, compile(GL_FRAGMENT_SHADER, CLOTH_FS));
    glLinkProgram(sc.cprog);
    GLint ok = 0;
    glGetProgramiv(sc.cprog, GL_LINK_STATUS, &ok);
    if (!ok) LOG("cloth shader failed to link");
    sc.cu_mvp = glGetUniformLocation(sc.cprog, "mvp");
    sc.cu_eye = glGetUniformLocation(sc.cprog, "eye");
    sc.cu_rgb = glGetUniformLocation(sc.cprog, "rgb");
}

// Rebuilds the cloth slab's buffers from the latest grid. False when there is no fresh cloth.
static bool update_cloth(Scene& sc) {
    if (sc.cpos.empty() || now_ms() - sc.cloth_ms > 1000) return false;
    if (!sc.cprog) init_cloth_shader(sc);
    if (!sc.cvbo) {
        glGenBuffers(1, &sc.cvbo);
        glGenBuffers(1, &sc.cibo);
    }
    subdivide(sc.cpos.data(), sc.cnx, sc.cny, sc.cfine);
    const int nx = 2 * sc.cnx - 1, ny = 2 * sc.cny - 1, n = nx * ny;
    // border loop, in order round the cloth
    std::vector<int> ring;
    for (int j = 0; j < ny - 1; j++) ring.push_back(j);
    for (int i = 0; i < nx - 1; i++) ring.push_back(i * ny + ny - 1);
    for (int j = ny - 1; j > 0; j--) ring.push_back((nx - 1) * ny + j);
    for (int i = nx - 1; i > 0; i--) ring.push_back(i * ny);
    const int nr = (int)ring.size();
    if (sc.cidx_nx != nx || sc.cidx_ny != ny) {
        std::vector<uint16_t> idx;
        for (int s = 0; s < 2; s++) {
            const uint16_t off = s * n;
            for (int i = 0; i + 1 < nx; i++)
                for (int j = 0; j + 1 < ny; j++) {
                    const uint16_t a = off + i * ny + j, b = a + ny, c = a + 1, d = a + ny + 1;
                    idx.insert(idx.end(), {a, b, d, a, d, c});
                }
        }
        for (int r = 0; r < nr; r++) {  // edge strip: 2 vertices per ring vertex, after both faces
            const uint16_t t0 = 2 * n + 2 * r, b0 = t0 + 1, t1 = 2 * n + 2 * ((r + 1) % nr), b1 = t1 + 1;
            idx.insert(idx.end(), {t0, b0, b1, t0, b1, t1});
        }
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sc.cibo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 2, idx.data(), GL_STATIC_DRAW);
        sc.cidx_n = (int)idx.size();
        sc.cidx_nx = nx;
        sc.cidx_ny = ny;
    }
    const float* p = sc.cfine.data();
    std::vector<float> nrm((size_t)n * 3, 0.f);
    auto acc = [&](int a, int b, int c) {
        const float u[3] = {p[b * 3] - p[a * 3], p[b * 3 + 1] - p[a * 3 + 1], p[b * 3 + 2] - p[a * 3 + 2]};
        const float v[3] = {p[c * 3] - p[a * 3], p[c * 3 + 1] - p[a * 3 + 1], p[c * 3 + 2] - p[a * 3 + 2]};
        const float nn[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        for (int k : {a, b, c})
            for (int r = 0; r < 3; r++) nrm[k * 3 + r] += nn[r];
    };
    for (int i = 0; i + 1 < nx; i++)
        for (int j = 0; j + 1 < ny; j++) {
            const int a = i * ny + j, b = a + ny, c = a + 1, d = a + ny + 1;
            acc(a, b, d);
            acc(a, d, c);
        }
    for (int k = 0; k < n; k++) {
        float* q = &nrm[k * 3];
        const float l = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]) + 1e-12f;
        q[0] /= l, q[1] /= l, q[2] /= l;
    }
    sc.cverts.resize(((size_t)2 * n + 2 * nr) * 9);
    const float h = CLOTH_THICK / 2;
    for (int s = 0; s < 2; s++) {
        const float sg = s == 0 ? 1.f : -1.f;
        for (int k = 0; k < n; k++) {
            float* o = &sc.cverts[((size_t)s * n + k) * 9];
            for (int r = 0; r < 3; r++) {
                o[r] = p[k * 3 + r] + sg * h * nrm[k * 3 + r];
                o[3 + r] = sg * nrm[k * 3 + r];
            }
            o[6] = (float)(k / ny) / (nx - 1);
            o[7] = (float)(k % ny) / (ny - 1);
            o[8] = sg;
        }
    }
    for (int r = 0; r < nr; r++) {
        const int k = ring[r];
        const int i = k / ny, j = k % ny;
        const int ii = i == 0 ? 1 : (i == nx - 1 ? nx - 2 : i), jj = j == 0 ? 1 : (j == ny - 1 ? ny - 2 : j);
        const int in = ii * ny + jj;  // a vertex inside the cloth from this border vertex
        float out[3], dn = 0;
        for (int c = 0; c < 3; c++) out[c] = p[k * 3 + c] - p[in * 3 + c];
        for (int c = 0; c < 3; c++) dn += out[c] * nrm[k * 3 + c];
        float l = 0;
        for (int c = 0; c < 3; c++) out[c] -= dn * nrm[k * 3 + c], l += out[c] * out[c];
        l = sqrtf(l) + 1e-12f;
        for (int s = 0; s < 2; s++) {
            float* o = &sc.cverts[((size_t)2 * n + 2 * r + s) * 9];
            const float sg = s == 0 ? 1.f : -1.f;
            for (int c = 0; c < 3; c++) {
                o[c] = p[k * 3 + c] + sg * h * nrm[k * 3 + c];
                o[3 + c] = out[c] / l;
            }
            o[6] = (float)i / (nx - 1);
            o[7] = (float)j / (ny - 1);
            o[8] = 0.f;
        }
    }
    glBindBuffer(GL_ARRAY_BUFFER, sc.cvbo);
    glBufferData(GL_ARRAY_BUFFER, sc.cverts.size() * sizeof(float), sc.cverts.data(), GL_DYNAMIC_DRAW);
    return true;
}

static bool init_swapchains(Xr& xr) {
    uint32_t n = 0;
    CHECK(xrEnumerateViewConfigurationViews(xr.instance, xr.system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0,
                                            &n, nullptr));
    std::vector<XrViewConfigurationView> v(n, {XR_TYPE_VIEW_CONFIGURATION_VIEW});
    CHECK(xrEnumerateViewConfigurationViews(xr.instance, xr.system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, n,
                                            &n, v.data()));
    uint32_t nf = 0;
    CHECK(xrEnumerateSwapchainFormats(xr.session, 0, &nf, nullptr));
    std::vector<int64_t> fmts(nf);
    CHECK(xrEnumerateSwapchainFormats(xr.session, nf, &nf, fmts.data()));
    int64_t fmt = fmts.empty() ? 0x8058 : fmts[0];
    for (int64_t x : fmts)
        if (x == 0x8C43) fmt = x;  // GL_SRGB8_ALPHA8
    glGenFramebuffers(1, &xr.fbo);
    for (int e = 0; e < 2 && e < (int)n; e++) {
        auto& eye = xr.eye[e];
        eye.w = (int)v[e].recommendedImageRectWidth;
        eye.h = (int)v[e].recommendedImageRectHeight;
        XrSwapchainCreateInfo ci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        ci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
        ci.format = fmt;
        ci.sampleCount = 1;
        ci.width = eye.w;
        ci.height = eye.h;
        ci.faceCount = ci.arraySize = ci.mipCount = 1;
        CHECK(xrCreateSwapchain(xr.session, &ci, &eye.sc));
        uint32_t ni = 0;
        CHECK(xrEnumerateSwapchainImages(eye.sc, 0, &ni, nullptr));
        eye.imgs.assign(ni, {XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR});
        CHECK(xrEnumerateSwapchainImages(eye.sc, ni, &ni, (XrSwapchainImageBaseHeader*)eye.imgs.data()));
        glGenRenderbuffers(1, &eye.depth);
        glBindRenderbuffer(GL_RENDERBUFFER, eye.depth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, eye.w, eye.h);
    }
    LOG("swapchains %dx%d per eye, format 0x%llx", xr.eye[0].w, xr.eye[0].h, (long long)fmt);
    return true;
}

// The cell from one viewpoint: every body (but those in `hide` when given, else those an overlay
// hides from the operator) and the cloth.
// Shared by the eyes and the overlays' camera views.
static void draw_cell(Scene& sc, const float* PV, const float* eye, const uint8_t* hide, bool cloth) {
    float M[16], MVP[16];
    glUseProgram(sc.prog);
    for (size_t b = 0; b < sc.vbo.size(); b++) {
        if (hide ? hide[b] != 0 : overlay_body_hidden((int)b)) continue;  // a camera view draws what it is told
        mat_pose(M, &sc.poses[b * 7], &sc.poses[b * 7 + 3]);
        mat_mul(MVP, PV, M);
        glUniformMatrix4fv(sc.u_mvp, 1, GL_FALSE, MVP);
        glUniformMatrix4fv(sc.u_model, 1, GL_FALSE, M);
        glBindBuffer(GL_ARRAY_BUFFER, sc.vbo[b]);
        for (int a = 0; a < 3; a++) {
            glEnableVertexAttribArray(a);
            glVertexAttribPointer(a, 3, GL_FLOAT, GL_FALSE, 36, (const void*)(uintptr_t)(a * 12));
        }
        glDrawArrays(GL_TRIANGLES, 0, sc.count[b]);
    }
    if (cloth) {
        glUseProgram(sc.cprog);
        glUniformMatrix4fv(sc.cu_mvp, 1, GL_FALSE, PV);
        glUniform3f(sc.cu_eye, eye[0], eye[1], eye[2]);
        glUniform3fv(sc.cu_rgb, 1, sc.crgb);
        glBindBuffer(GL_ARRAY_BUFFER, sc.cvbo);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sc.cibo);
        for (int a = 0; a < 3; a++) {
            glEnableVertexAttribArray(a);
            glVertexAttribPointer(a, 3, GL_FLOAT, GL_FALSE, 36, (const void*)(uintptr_t)(a * 12));
        }
        glDrawElements(GL_TRIANGLES, sc.cidx_n, GL_UNSIGNED_SHORT, nullptr);
        glUseProgram(sc.prog);
    }
}

// Draws the cell into both eyes; fills `views` for the projection layer. False when there is nothing to show.
static bool render(Xr& xr, Scene& sc, XrTime t, XrCompositionLayerProjectionView* views) {
    const bool have_cell = !sc.vbo.empty() && !sc.poses.empty() && now_ms() - sc.pose_ms <= 1000;
    if (!have_cell && !overlay_wants_frame()) return false;
    XrViewLocateInfo li{XR_TYPE_VIEW_LOCATE_INFO};
    li.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    li.displayTime = t;
    li.space = xr.stage;
    XrViewState vs{XR_TYPE_VIEW_STATE};
    XrView v[2] = {{XR_TYPE_VIEW}, {XR_TYPE_VIEW}};
    uint32_t n = 0;
    if (XR_FAILED(xrLocateViews(xr.session, &li, &vs, 2, &n, v)) || n != 2) return false;
    if (!(vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT)) return false;

    const bool cloth = have_cell && update_cloth(sc);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    if (have_cell)
        overlay_offscreen([&](const float* PV, const float* eye, const uint8_t* hide) {
            draw_cell(sc, PV, eye, hide, cloth);
        });
    glUseProgram(sc.prog);
    for (int e = 0; e < 2; e++) {
        auto& eye = xr.eye[e];
        uint32_t idx = 0;
        XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
        xrAcquireSwapchainImage(eye.sc, &ai, &idx);
        XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
        wi.timeout = XR_INFINITE_DURATION;
        xrWaitSwapchainImage(eye.sc, &wi);

        glBindFramebuffer(GL_FRAMEBUFFER, xr.fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, eye.imgs[idx].image, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, eye.depth);
        glViewport(0, 0, eye.w, eye.h);
        glClearColor(0, 0, 0, 0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        float P[16], V[16], PV[16];
        mat_proj(P, v[e].fov, 0.05f, 50.f);
        mat_view(V, v[e].pose);
        mat_mul(PV, P, V);
        const float eye_pos[3] = {v[e].pose.position.x, v[e].pose.position.y, v[e].pose.position.z};
        if (have_cell) draw_cell(sc, PV, eye_pos, nullptr, cloth);
        overlay_draw(PV, eye_pos);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
        xrReleaseSwapchainImage(eye.sc, &ri);

        views[e] = {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
        views[e].pose = v[e].pose;
        views[e].fov = v[e].fov;
        views[e].subImage.swapchain = eye.sc;
        views[e].subImage.imageRect = {{0, 0}, {eye.w, eye.h}};
    }
    return true;
}

// -- per-frame --------------------------------------------------------------------------------------
static void append_pose(std::string& s, const XrPosef& p) {
    char b[192];
    snprintf(b, sizeof b, "\"p\":[%.5f,%.5f,%.5f],\"q\":[%.6f,%.6f,%.6f,%.6f]", p.position.x, p.position.y,
             p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
    s += b;
}

static float get_float(Xr& xr, XrAction a, int i) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = a;
    gi.subactionPath = xr.hand[i];
    XrActionStateFloat st{XR_TYPE_ACTION_STATE_FLOAT};
    return XR_SUCCEEDED(xrGetActionStateFloat(xr.session, &gi, &st)) && st.isActive ? st.currentState : 0.f;
}

static bool get_bool(Xr& xr, XrAction a, int i) {
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = a;
    gi.subactionPath = xr.hand[i];
    XrActionStateBoolean st{XR_TYPE_ACTION_STATE_BOOLEAN};
    return XR_SUCCEEDED(xrGetActionStateBoolean(xr.session, &gi, &st)) && st.isActive && st.currentState;
}

// An XrTime as CLOCK_MONOTONIC ms (the clock now_ms() and the pongs use); negative when it can't be converted.
static double xr_time_ms(Xr& xr, XrTime t) {
    timespec ts;
    if (xr.to_timespec && XR_SUCCEEDED(xr.to_timespec(xr.instance, t, &ts))) return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
    if (xr.have_offset) return (double)(t - xr.xr_minus_mono_ns) / 1e6;
    return -1;
}

// t0_ms: the CLOCK_MONOTONIC instant the poses are located at (latency t0); negative to leave it out.
static std::string build_frame(Xr& xr, XrTime t, double t0_ms, uint64_t seq, int epoch) {
    std::string s;
    char b[256];
    snprintf(b, sizeof b, "{\"type\":\"frame\",\"src\":\"native\",\"seq\":%llu,\"epoch\":%d,\"t\":%.3f,\"xr_time\":%lld",
             (unsigned long long)seq, epoch, now_ms(), (long long)t);
    s += b;
    if (t0_ms >= 0) {
        snprintf(b, sizeof b, ",\"t0\":%.3f", t0_ms);
        s += b;
    }

    XrSpaceLocation head{XR_TYPE_SPACE_LOCATION};
    if (XR_SUCCEEDED(xrLocateSpace(xr.view, xr.stage, t, &head)) &&
        (head.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) &&
        (head.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT)) {
        s += ",\"head\":{";
        append_pose(s, head.pose);
        s += "}";
    }

    s += ",\"hands\":{";
    bool first = true;
    const char* names[2] = {"left", "right"};
    for (int i = 0; i < 2; i++) {
        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = xr.grip;
        gi.subactionPath = xr.hand[i];
        XrActionStatePose ps{XR_TYPE_ACTION_STATE_POSE};
        if (XR_FAILED(xrGetActionStatePose(xr.session, &gi, &ps)) || !ps.isActive) continue;

        XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
        xrLocateSpace(xr.grip_space[i], xr.stage, t, &loc);
        const XrSpaceLocationFlags f = loc.locationFlags;
        const bool valid = (f & XR_SPACE_LOCATION_POSITION_VALID_BIT) && (f & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT);
        const bool tracked = valid && (f & XR_SPACE_LOCATION_POSITION_TRACKED_BIT) &&
                             (f & XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT);

        XrActionStateVector2f stick{XR_TYPE_ACTION_STATE_VECTOR2F};
        gi.action = xr.stick;
        xrGetActionStateVector2f(xr.session, &gi, &stick);

        snprintf(b, sizeof b,
                 "%s\"%s\":{\"tracked\":%s,\"trigger\":%.4f,\"squeeze\":%.4f,\"a\":%s,\"b\":%s,"
                 "\"stick\":[%.4f,%.4f],\"stick_press\":%s",
                 first ? "" : ",", names[i], tracked ? "true" : "false", get_float(xr, xr.trigger, i),
                 get_float(xr, xr.squeeze, i), get_bool(xr, xr.primary, i) ? "true" : "false",
                 get_bool(xr, xr.secondary, i) ? "true" : "false", stick.isActive ? stick.currentState.x : 0.f,
                 stick.isActive ? stick.currentState.y : 0.f, get_bool(xr, xr.stick_click, i) ? "true" : "false");
        s += b;
        if (valid) {
            s += ",";
            append_pose(s, loc.pose);
        }
        s += "}";
        first = false;
    }
    s += "}";
    if (overlay_captures_input()) s += ",\"menu\":true";  // the options menu owns the controllers
    s += "}";
    return s;
}

// The overlays' input for this frame (overlay.h): head, both controllers' aim and grip poses, buttons.
static void fill_ui(Xr& xr, Scene& sc, XrTime t, UiFrame& f) {
    f.now_ms = now_ms();
    f.display_ms = xr_time_ms(xr, t);
    XrSpaceLocation head{XR_TYPE_SPACE_LOCATION};
    const XrSpaceLocationFlags need = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
    auto copy = [](const XrPosef& p, float* pos, float* q) {
        pos[0] = p.position.x, pos[1] = p.position.y, pos[2] = p.position.z;
        q[0] = p.orientation.x, q[1] = p.orientation.y, q[2] = p.orientation.z, q[3] = p.orientation.w;
    };
    if (XR_SUCCEEDED(xrLocateSpace(xr.view, xr.stage, t, &head)) && (head.locationFlags & need) == need) {
        f.head_valid = true;
        copy(head.pose, f.head_p, f.head_q);
    }
    for (int i = 0; i < 2; i++) {
        UiHand& h = f.hand[i];
        XrSpaceLocation aim{XR_TYPE_SPACE_LOCATION}, grip{XR_TYPE_SPACE_LOCATION};
        h.valid = XR_SUCCEEDED(xrLocateSpace(xr.aim_space[i], xr.stage, t, &aim)) && (aim.locationFlags & need) == need;
        if (h.valid) copy(aim.pose, h.aim_p, h.aim_q);
        if (XR_SUCCEEDED(xrLocateSpace(xr.grip_space[i], xr.stage, t, &grip)) && (grip.locationFlags & need) == need)
            copy(grip.pose, h.grip_p, h.grip_q);
        h.trigger = get_float(xr, xr.trigger, i);
        h.squeeze = get_float(xr, xr.squeeze, i);
        h.menu = get_bool(xr, xr.menu, i);
        h.primary = get_bool(xr, xr.primary, i);
        h.secondary = get_bool(xr, xr.secondary, i);
        h.stick_click = get_bool(xr, xr.stick_click, i);
        XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
        gi.action = xr.stick;
        gi.subactionPath = xr.hand[i];
        XrActionStateVector2f st{XR_TYPE_ACTION_STATE_VECTOR2F};
        if (XR_SUCCEEDED(xrGetActionStateVector2f(xr.session, &gi, &st)) && st.isActive)
            h.stick[0] = st.currentState.x, h.stick[1] = st.currentState.y;
    }
    const bool fresh = !sc.poses.empty() && now_ms() - sc.pose_ms <= 1000;
    f.body_poses = fresh ? sc.poses.data() : nullptr;
    f.nbody = fresh ? (int)sc.vbo.size() : 0;
    f.pose_seq = sc.pose_seq;
}

static void handle_message(Xr& xr, Net& net, Scene& sc, const std::string& m) {
    if (m.size() >= 4 && memcmp(m.data(), "FCPS", 4) == 0) {
        take_poses(sc, m);
        return;
    }
    if (m.size() >= 4 && memcmp(m.data(), "FCCL", 4) == 0) {
        take_cloth(sc, m);
        return;
    }
    if (overlay_message(m)) return;
    const std::string type = json_str(m, "type");
    if (type == "ping") {
        char b[160];
        snprintf(b, sizeof b, "{\"type\":\"pong\",\"s\":\"%s\",\"t\":%.3f}", json_str(m, "s").c_str(), now_ms());
        net.send(b);
    } else if (type == "haptic" && xr.running) {
        const std::string hand = json_str(m, "hand");
        const int i = hand == "left" ? 0 : hand == "right" ? 1 : -1;
        if (i < 0) return;
        XrHapticVibration v{XR_TYPE_HAPTIC_VIBRATION};
        v.amplitude = (float)json_num(m, "intensity", 0.5);
        v.duration = (XrDuration)(json_num(m, "ms", 30.0) * 1e6);
        v.frequency = XR_FREQUENCY_UNSPECIFIED;
        XrHapticActionInfo hi{XR_TYPE_HAPTIC_ACTION_INFO};
        hi.action = xr.haptic;
        hi.subactionPath = xr.hand[i];
        xrApplyHapticFeedback(xr.session, &hi, (const XrHapticBaseHeader*)&v);
    }
}

static bool poll_xr_events(Xr& xr, Net& net, int& epoch) {
    XrEventDataBuffer ev{XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(xr.instance, &ev) == XR_SUCCESS) {
        asm_on_event(ev);
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            auto* e = (XrEventDataSessionStateChanged*)&ev;
            xr.state = e->state;
            LOG("session state %d", (int)e->state);
            if (e->state == XR_SESSION_STATE_READY) {
                XrSessionBeginInfo bi{XR_TYPE_SESSION_BEGIN_INFO};
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                if (XR_SUCCEEDED(xrBeginSession(xr.session, &bi))) {
                    xr.running = true;
                    request_max_refresh(xr);
                    net.send("{\"type\":\"start\",\"mode\":\"native\"}");
                }
            } else if (e->state == XR_SESSION_STATE_STOPPING) {
                xrEndSession(xr.session);
                xr.running = false;
                net.send("{\"type\":\"end\"}");
            } else if (e->state == XR_SESSION_STATE_EXITING || e->state == XR_SESSION_STATE_LOSS_PENDING) {
                return false;
            }
        } else if (ev.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) {
            epoch++;  // origin moved: the Mac drops any clutch reference
            char b[64];
            snprintf(b, sizeof b, "{\"type\":\"reset\",\"epoch\":%d}", epoch);
            net.send(b);
        } else if (ev.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
            return false;
        }
        ev = {XR_TYPE_EVENT_DATA_BUFFER};
    }
    return true;
}

static void on_cmd(android_app*, int32_t cmd) { LOG("app cmd %d", cmd); }

void android_main(android_app* app) {
    JNIEnv* env = nullptr;
    app->activity->vm->AttachCurrentThread(&env, nullptr);
    app->onAppCmd = on_cmd;

    Net net;
    net.open();
    net.read_pin(app->activity->externalDataPath);

    Xr xr;
    Scene scene;
    bool alive = init_xr(app, xr);
    if (!alive) {
        LOG("OpenXR init failed; exiting");
        ANativeActivity_finish(app->activity);
    } else {
        load_scene(scene, app->activity->externalDataPath);
        asm_init(app->activity->externalDataPath, {xr.instance, xr.session, xr.stage, xr.view, {xr.grip_space[0], xr.grip_space[1]},
                 {xr.hand[0], xr.hand[1]}, xr.trigger, xr.squeeze, xr.stick, xr.primary, xr.secondary, xr.stick_click, xr.haptic});
        OverlayHost host;
        host.files_dir = app->activity->externalDataPath;
        host.send = [&net](const std::string& s) { net.send(s); };
        overlay_init(host);
    }

    uint64_t seq = 0;
    int epoch = 0;
    double last_hello = 0;
    bool shown_any = false;
    uint32_t shown_seq = 0;  // the last pose packet reported on screen
    while (!app->destroyRequested) {
        int events;
        android_poll_source* src = nullptr;
        int timeout = xr.running ? 0 : 100;
        while (ALooper_pollOnce(timeout, nullptr, &events, (void**)&src) >= 0) {
            if (src) src->process(app, src);
            if (app->destroyRequested) break;
            timeout = 0;
        }
        if (!alive) continue;
        if (!poll_xr_events(xr, net, epoch)) {
            ANativeActivity_finish(app->activity);
            alive = false;
            continue;
        }
        net.poll_beacon();
        std::string m;
        while (net.receive(m)) handle_message(xr, net, scene, m);
        if (!xr.running) continue;

        if (now_ms() - last_hello > 2000) {  // UDP can lose the first one, and the Mac may restart
            net.send("{\"type\":\"start\",\"mode\":\"native\"}");
            last_hello = now_ms();
        }

        XrFrameWaitInfo wi{XR_TYPE_FRAME_WAIT_INFO};
        XrFrameState fs{XR_TYPE_FRAME_STATE};
        if (XR_FAILED(xrWaitFrame(xr.session, &wi, &fs))) continue;
        XrFrameBeginInfo bi{XR_TYPE_FRAME_BEGIN_INFO};
        xrBeginFrame(xr.session, &bi);

        if (xr.state == XR_SESSION_STATE_FOCUSED) {
            XrActiveActionSet aas{xr.set, XR_NULL_PATH};
            XrActionsSyncInfo si{XR_TYPE_ACTIONS_SYNC_INFO};
            si.countActiveActionSets = 1;
            si.activeActionSets = &aas;
            xrSyncActions(xr.session, &si);
            asm_update(fs.predictedDisplayTime);

            XrTime t = fs.predictedDisplayTime;
            double t0_ms = -1;
            if (xr.to_xr_time) {
                timespec ts;
                clock_gettime(CLOCK_MONOTONIC, &ts);
                if (XR_SUCCEEDED(xr.to_xr_time(xr.instance, &ts, &t))) {
                    const int64_t mono_ns = (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
                    t0_ms = mono_ns / 1e6;
                    xr.xr_minus_mono_ns = t - mono_ns;
                    xr.have_offset = true;
                } else {
                    t = fs.predictedDisplayTime;
                }
            }
            if (t0_ms < 0) t0_ms = xr_time_ms(xr, t);
            UiFrame ui;
            fill_ui(xr, scene, fs.predictedDisplayTime, ui);
            overlay_update(ui);
            net.send(build_frame(xr, t, t0_ms, seq++, epoch));
        }

        XrCompositionLayerPassthroughFB pl{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
        pl.layerHandle = xr.pt_layer;
        pl.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        XrCompositionLayerProjectionView pviews[2];
        XrCompositionLayerProjection proj{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        proj.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        proj.space = xr.stage;
        proj.viewCount = 2;
        proj.views = pviews;
        const XrCompositionLayerBaseHeader* layers[] = {(const XrCompositionLayerBaseHeader*)&pl,
                                                        (const XrCompositionLayerBaseHeader*)&proj};
        uint32_t nlayers = 0;
        if (fs.shouldRender) nlayers = render(xr, scene, fs.predictedDisplayTime, pviews) ? 2 : 1;
        XrFrameEndInfo fe{XR_TYPE_FRAME_END_INFO};
        fe.displayTime = fs.predictedDisplayTime;
        fe.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        fe.layerCount = nlayers;
        fe.layers = layers;
        xrEndFrame(xr.session, &fe);
        // the first frame drawing a new pose packet: report it for the latency chain (t6, t7)
        if (nlayers == 2 && (!shown_any || scene.pose_seq != shown_seq)) {
            const double t7 = xr_time_ms(xr, fe.displayTime);
            if (t7 >= 0) {
                char b[128];
                snprintf(b, sizeof b, "{\"type\":\"shown\",\"id\":%u,\"t6\":%.3f,\"t7\":%.3f}", scene.pose_seq,
                         scene.pose_ms, t7);
                net.send(b);
            }
            shown_any = true;
            shown_seq = scene.pose_seq;
        }
    }

    if (xr.session) xrDestroySession(xr.session);
    if (xr.instance) xrDestroyInstance(xr.instance);
    app->activity->vm->DetachCurrentThread();
}

// The options menu (menu.h) and the cell's own actions in it.
#include "menu.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "overlay.h"

namespace {
enum Kind { ACTION, CHOICE, TOGGLE, LINK, BACK, CLOSE };
struct Item {
    Kind kind;
    std::string label;
    int order;
    int seq;
    std::function<void()> fn;
    std::function<std::string()> value;
    std::function<void(int)> step;
    std::function<bool()> get;
    std::function<void(bool)> set;
    int target = 0;
    std::string icon;
};
struct Page {
    std::string title;
    std::vector<Item> items;
    int parent = 0;
};

std::vector<Page>& pages() {
    static std::vector<Page> p{{"Options", {}, 0}};
    return p;
}
int g_seq = 0;
OverlayHost g_host;

// panel
constexpr int kW = 640, kTitle = 76, kRow = 62, kPad = 14;
constexpr float kWidthM = 0.42f;
bool g_open = false, g_dirty = true;
int g_page = 0, g_hover = -1, g_hover_hand = -1;
float g_p[3], g_q[4], g_h = 0.3f;
Canvas g_cv;
double g_drawn_ms = 0;
bool g_menu_was[2] = {false, false}, g_trig_armed[2] = {true, true};
int g_stick_was[2] = {0, 0};
bool g_hit[2] = {false, false};
float g_hit_p[2][3], g_aim_p[2][3], g_aim_end[2][3];

std::vector<Item*> rows() {
    Page& pg = pages()[g_page];
    std::vector<Item*> r;
    for (auto& it : pg.items) r.push_back(&it);
    std::stable_sort(r.begin(), r.end(), [](Item* a, Item* b) { return a->order < b->order; });
    return r;
}

void add(int page, Item it) {
    if (page < 0 || page >= (int)pages().size()) return;
    it.seq = g_seq++;
    pages()[page].items.push_back(std::move(it));
    g_dirty = true;
}

std::string value_of(const Item& it) {
    switch (it.kind) {
        case CHOICE: return it.value ? it.value() : "";
        case TOGGLE: return it.get && it.get() ? "on" : "off";
        case LINK: return ">";
        default: return "";
    }
}

void redraw() {
    auto r = rows();
    const int H = kTitle + (int)r.size() * kRow + kPad;
    if (g_cv.w != kW || g_cv.h != H) g_cv.resize(kW, H);
    g_cv.clear(0x00000000);
    g_cv.rect(0, 0, kW, H, 0x1C2026EE, 22);
    const std::string title = pages()[g_page].title;
    g_cv.text(kPad + 10, (kTitle - Canvas::line_height(1.1f)) / 2, title, 0xF2F4F6FF, 1.1f);
    g_cv.rect(kPad, kTitle - 3, kW - 2 * kPad, 2, 0x3A424AFF);
    for (size_t i = 0; i < r.size(); i++) {
        const int y = kTitle + (int)i * kRow;
        if ((int)i == g_hover) g_cv.rect(kPad, y + 4, kW - 2 * kPad, kRow - 8, 0x3B82C4FF, 12);
        const Item& it = *r[i];
        const int ty = y + (kRow - Canvas::line_height()) / 2;
        const char* icon = !it.icon.empty() ? it.icon.c_str() : it.kind == CLOSE ? "close" : it.kind == BACK ? "back" : nullptr;
        const int ix = kPad + 14;
        if (icon) g_cv.icon(ix, y + (kRow - 34) / 2, icon, 0xC9D3DCFF, 34);
        g_cv.text(ix + 46, ty, it.label, 0xE8EBEEFF);
        const std::string v = value_of(it);
        if (!v.empty()) {
            const uint32_t c = it.kind == TOGGLE ? (v == "on" ? 0x7FD27FFF : 0x9AA4ADFF) : 0xC9D3DCFF;
            g_cv.text(kW - kPad - 14 - g_cv.text_width(v), ty, v, c);
        }
    }
    g_cv.upload();
    g_h = kWidthM * H / kW;
    g_dirty = false;
}

void place(const UiFrame& f) {
    // 0.55 m ahead of the head on the horizontal, 0.15 m below the eyes, tilted to face them
    const float fwd0[3] = {0, 0, -1};
    float fwd[3];
    ui::quat_rotate(f.head_q, fwd0, fwd);
    float n = sqrtf(fwd[0] * fwd[0] + fwd[2] * fwd[2]);
    if (n < 1e-3f) fwd[0] = 0, fwd[2] = -1, n = 1;
    g_p[0] = f.head_p[0] + 0.55f * fwd[0] / n;
    g_p[1] = f.head_p[1] - 0.15f;
    g_p[2] = f.head_p[2] + 0.55f * fwd[2] / n;
    ui::face_toward(g_p, f.head_p, atan2f(0.15f, 0.55f), g_q);
}

void activate(Item& it, int dir) {
    switch (it.kind) {
        case ACTION: if (it.fn) it.fn(); break;
        case CHOICE: if (it.step) it.step(dir); break;
        case TOGGLE: if (it.get && it.set) it.set(!it.get()); break;
        case LINK:
            pages()[it.target].parent = g_page;
            g_page = it.target;
            g_hover = -1;
            break;
        case BACK: g_page = pages()[g_page].parent; g_hover = -1; break;
        case CLOSE: g_open = false; break;
    }
    g_dirty = true;
}

void ensure_nav() {
    for (size_t p = 0; p < pages().size(); p++) {
        auto& items = pages()[p].items;
        const Kind k = p == 0 ? CLOSE : BACK;
        if (std::none_of(items.begin(), items.end(), [k](const Item& i) { return i.kind == k; })) {
            Item it{k, p == 0 ? "Close" : "Back", p == 0 ? 1000 : -1000, g_seq++};
            items.push_back(it);
        }
    }
}

void update(const UiFrame& f) {
    const UiHand& L = f.hand[0];
    if (L.menu && !g_menu_was[0]) {
        g_open = !g_open;
        if (g_open && f.head_valid) {
            ensure_nav();
            g_page = 0;
            place(f);
            g_dirty = true;
        }
    }
    g_menu_was[0] = L.menu;
    if (!g_open) return;
    int hover = -1, hover_hand = -1;
    float best = 1e9f;
    auto r = rows();
    for (int i = 0; i < 2; i++) {
        const UiHand& h = f.hand[i];
        g_hit[i] = false;
        if (!h.valid) continue;
        float d, u, v;
        memcpy(g_aim_p[i], h.aim_p, sizeof g_aim_p[i]);
        const float fwd0[3] = {0, 0, -1};
        float fwd[3];
        ui::quat_rotate(h.aim_q, fwd0, fwd);
        float len = 1.2f;
        if (ui::ray_quad(h.aim_p, h.aim_q, g_p, g_q, kWidthM, g_h, d, u, v)) {
            len = d;
            g_hit[i] = true;
            const int row = (int)((v * g_cv.h - kTitle) / kRow);
            if (v * g_cv.h >= kTitle && row >= 0 && row < (int)r.size() && d < best) {
                best = d, hover = row, hover_hand = i;
            }
        }
        for (int k = 0; k < 3; k++) {
            g_aim_end[i][k] = h.aim_p[k] + len * fwd[k];
            g_hit_p[i][k] = g_aim_end[i][k];
        }
    }
    if (hover != g_hover) g_dirty = true;
    g_hover = hover, g_hover_hand = hover_hand;
    for (int i = 0; i < 2; i++) {
        const UiHand& h = f.hand[i];
        const bool pulled = h.trigger > 0.7f;
        if (pulled && g_trig_armed[i] && g_hover >= 0 && g_hover_hand == i) activate(*r[g_hover], +1);
        if (pulled) g_trig_armed[i] = false;
        if (h.trigger < 0.35f) g_trig_armed[i] = true;
        const int s = h.stick[0] > 0.7f ? 1 : (h.stick[0] < -0.7f ? -1 : 0);
        if (s && s != g_stick_was[i] && g_hover >= 0 && g_hover_hand == i && r[g_hover]->kind == CHOICE)
            activate(*r[g_hover], s);
        g_stick_was[i] = s;
    }
    if (g_dirty || f.now_ms - g_drawn_ms > 300) {  // values can change behind the menu's back
        redraw();
        g_drawn_ms = f.now_ms;
    }
}

void draw(const float* PV, const float*) {
    if (!g_open || !g_cv.tex) return;
    glDisable(GL_DEPTH_TEST);   // always on top: it is the thing being pointed at
    ui::draw_quad(PV, g_p, g_q, kWidthM, g_h, g_cv.tex);
    for (int i = 0; i < 2; i++) {
        if (!g_hit[i] && g_hover_hand != i) {
            const float c[4] = {0.8f, 0.85f, 0.9f, 0.5f};
            ui::draw_line(PV, g_aim_p[i], g_aim_end[i], c);
            continue;
        }
        const float c[4] = {0.35f, 0.65f, 1.0f, 1.0f};
        ui::draw_line(PV, g_aim_p[i], g_aim_end[i], c);
        ui::draw_dot(PV, g_hit_p[i], 10.f, c);
    }
    glEnable(GL_DEPTH_TEST);
}

bool captures() { return g_open; }

void init(const OverlayHost& h) {
    g_host = h;
    // the cell's actions: the Mac carries them out (scripts/quest_sim.py)
    menu::action(menu::kRoot, "Re-place cell in front of me", [] { menu::send("{\"type\":\"action\",\"name\":\"replace\"}"); }, 20, "replace");
    menu::action(menu::kRoot, "Reset cloth and cubes", [] { menu::send("{\"type\":\"action\",\"name\":\"reset\"}"); }, 21, "reset");
    menu::action(menu::kRoot, "Arms home", [] { menu::send("{\"type\":\"action\",\"name\":\"home\"}"); }, 22, "home");
}

Overlay kMenu = {"menu", init, nullptr, update, nullptr, draw, captures, captures, nullptr};
OverlayRegistrar reg(&kMenu);
}  // namespace

namespace menu {
int page(const std::string& title) {
    pages().push_back({title, {}, 0});
    return (int)pages().size() - 1;
}
void action(int p, const std::string& label, std::function<void()> fn, int order, const char* icon) {
    Item it{ACTION, label, order};
    if (icon) it.icon = icon;
    it.fn = std::move(fn);
    add(p, std::move(it));
}
void choice(int p, const std::string& label, std::function<std::string()> value, std::function<void(int)> step,
            int order, const char* icon) {
    Item it{CHOICE, label, order};
    if (icon) it.icon = icon;
    it.value = std::move(value);
    it.step = std::move(step);
    add(p, std::move(it));
}
void toggle(int p, const std::string& label, std::function<bool()> get, std::function<void(bool)> set, int order,
            const char* icon) {
    Item it{TOGGLE, label, order};
    if (icon) it.icon = icon;
    it.get = std::move(get);
    it.set = std::move(set);
    add(p, std::move(it));
}
void link(int p, const std::string& label, int target, int order, const char* icon) {
    Item it{LINK, label, order};
    if (icon) it.icon = icon;
    it.target = target;
    add(p, std::move(it));
}
void refresh() { g_dirty = true; }
bool is_open() { return g_open; }
void close() { g_open = false; }
void send(const std::string& json) {
    if (g_host.send) g_host.send(json);
}
}  // namespace menu

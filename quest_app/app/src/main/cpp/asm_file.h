// assembly.bin parser (format: foldcell/real_cell/guide_export.py). No GL, no Android: the app uploads
// what this finds, and tests/test_assembly_math.py runs it on the Mac against the Python reader.
#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "asm_math.h"

namespace asmf {

using asmm::V3;
constexpr uint32_t kVersion = 3;

struct MeshRef {
    size_t off = 0;   // nv x 6 float32 (position, normal) start here in the buffer
    uint32_t nv = 0;
};
struct ImageRef {
    size_t off = 0, len = 0;  // PNG or JPEG bytes
};
struct Inst {
    uint32_t mesh;
    V3 at, explode, rgb;
    uint32_t role;  // 0 install, 1 target, 2 the breadboard hole grid
};
struct Hole {
    V3 p;
    uint32_t kind, flags;
};
struct Check {
    V3 p;
    float tol;
    int label;
};
struct Step {
    uint32_t where;  // 0 table, 1 bench
    int panel, picture;
    std::vector<Inst> insts;
    std::vector<Hole> holes;
    std::vector<Check> checks;
};
struct RegHole {
    V3 p;
    int label;
};
struct File {
    uint32_t version = 0;
    std::vector<MeshRef> meshes;
    std::vector<ImageRef> images;
    std::vector<Step> steps;
    std::vector<RegHole> reg;
    float grid_front = 0, pitch = 0.0254f;
    int grid_rows = 0, grid_holes = 0;
    int list_img = -1, font_img = -1;
    std::vector<float> rows;  // 2 per step: top, bottom of its row in the step-list image (0..1)
    std::vector<std::string> titles;
};

struct Reader {
    const uint8_t* b;
    size_t n, o = 0;
    bool ok = true;
    template <typename T>
    T get() {
        T v{};
        if (o + sizeof(T) > n) { ok = false; return v; }
        memcpy(&v, b + o, sizeof(T));
        o += sizeof(T);
        return v;
    }
    V3 v() { V3 r; r.x = get<float>(); r.y = get<float>(); r.z = get<float>(); return r; }
    bool skip(size_t len, bool pad) {
        if (o + len > n) { ok = false; return false; }
        o += len + (pad ? (4 - len % 4) % 4 : 0);
        return true;
    }
};

// False with `err` set when the buffer is not a whole assembly.bin of this version. Image indices
// that point nowhere become -1 and instances of missing meshes are dropped, so the app never indexes
// out of range.
inline bool parse(const uint8_t* b, size_t n, File& f, std::string& err) {
    f = File();
    if (n < 12 || memcmp(b, "FCAS", 4) != 0) { err = "not an assembly.bin"; return false; }
    Reader r{b, n};
    r.o = 4;
    f.version = r.get<uint32_t>();
    if (f.version != kVersion) { err = "version " + std::to_string(f.version) + ", want " + std::to_string(kVersion); return false; }
    const uint32_t nm = r.get<uint32_t>();
    for (uint32_t i = 0; r.ok && i < nm; i++) {
        MeshRef m;
        m.nv = r.get<uint32_t>();
        m.off = r.o;
        if (r.skip((size_t)m.nv * 24, false)) f.meshes.push_back(m);
    }
    const uint32_t ni = r.get<uint32_t>();
    for (uint32_t i = 0; r.ok && i < ni; i++) {
        ImageRef im;
        im.len = r.get<uint32_t>();
        im.off = r.o;
        if (r.skip(im.len, true)) f.images.push_back(im);
    }
    const int nimg = (int)f.images.size();
    auto img = [&](int i) { return i >= 0 && i < nimg ? i : -1; };
    const uint32_t ns = r.get<uint32_t>();
    for (uint32_t i = 0; r.ok && i < ns && i < 1024; i++) {
        Step s;
        s.where = r.get<uint32_t>();
        s.panel = img(r.get<int32_t>());
        s.picture = img(r.get<int32_t>());
        uint32_t k = r.get<uint32_t>();
        for (uint32_t j = 0; r.ok && j < k; j++) {
            Inst in;
            in.mesh = r.get<uint32_t>();
            in.at = r.v();
            in.explode = r.v();
            in.rgb = r.v();
            in.role = r.get<uint32_t>();
            if (in.mesh < f.meshes.size()) s.insts.push_back(in);
        }
        k = r.get<uint32_t>();
        for (uint32_t j = 0; r.ok && j < k; j++) {
            Hole h;
            h.p = r.v();
            h.kind = r.get<uint32_t>();
            h.flags = r.get<uint32_t>();
            s.holes.push_back(h);
        }
        k = r.get<uint32_t>();
        for (uint32_t j = 0; r.ok && j < k; j++) {
            Check c;
            c.p = r.v();
            c.tol = r.get<float>();
            c.label = img(r.get<int32_t>());
            s.checks.push_back(c);
        }
        f.steps.push_back(s);
    }
    const uint32_t nr = r.get<uint32_t>();
    for (uint32_t i = 0; r.ok && i < nr && i < 64; i++) {
        RegHole h;
        h.p = r.v();
        h.label = img(r.get<int32_t>());
        f.reg.push_back(h);
    }
    f.grid_front = r.get<float>();
    f.pitch = r.get<float>();
    f.grid_rows = (int)r.get<uint32_t>();
    f.grid_holes = (int)r.get<uint32_t>();
    f.list_img = img(r.get<int32_t>());
    const uint32_t nrow = r.get<uint32_t>();
    for (uint32_t i = 0; r.ok && i < nrow && i < 1024; i++) {
        f.rows.push_back(r.get<float>());
        f.rows.push_back(r.get<float>());
    }
    f.font_img = img(r.get<int32_t>());
    for (size_t i = 0; r.ok && i < f.steps.size(); i++) {
        const uint32_t len = r.get<uint32_t>();
        const size_t at = r.o;
        if (r.skip(len, true)) f.titles.emplace_back((const char*)b + at, len);
    }
    const uint32_t nj = r.get<uint32_t>();  // the step model as JSON: not parsed here
    r.skip(nj, true);
    if (!r.ok) { err = "truncated"; return false; }
    if (r.o != n) { err = "trailing bytes"; return false; }
    if (f.steps.empty()) { err = "no steps"; return false; }
    if (f.rows.size() != 2 * f.steps.size() || f.titles.size() != f.steps.size()) { err = "step tables disagree"; return false; }
    return true;
}

}  // namespace asmf

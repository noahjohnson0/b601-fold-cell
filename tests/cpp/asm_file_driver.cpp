// Host driver for quest_app/app/src/main/cpp/asm_file.h: parse an assembly.bin, print what the app
// would see (tests/test_guide_export.py compares it with the Python reader).
#include <cstdio>
#include <vector>

#include "asm_file.h"

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    FILE* f = fopen(argv[1], "rb");
    if (!f) return 2;
    std::vector<uint8_t> b;
    int c;
    while ((c = fgetc(f)) != EOF) b.push_back((uint8_t)c);
    fclose(f);
    asmf::File fl;
    std::string err;
    if (!asmf::parse(b.data(), b.size(), fl, err)) { printf("error %s\n", err.c_str()); return 1; }
    size_t nv = 0;
    for (auto& m : fl.meshes) nv += m.nv;
    printf("ok %u %zu %zu %zu %zu %zu\n", fl.version, fl.meshes.size(), nv, fl.images.size(), fl.steps.size(), fl.reg.size());
    printf("grid %.6f %.6f %d %d %d %d\n", fl.grid_front, fl.pitch, fl.grid_rows, fl.grid_holes, fl.list_img, fl.font_img);
    for (auto& s : fl.steps) {
        float sx = 0;
        for (auto& i : s.insts) sx += i.at.y + i.explode.z + (float)i.mesh;
        for (auto& h : s.holes) sx += h.p.x + h.p.y;
        printf("step %u %d %d %zu %zu %zu %.5f\n", s.where, s.panel, s.picture, s.insts.size(), s.holes.size(), s.checks.size(), sx);
    }
    for (auto& t : fl.titles) printf("title %s\n", t.c_str());
    return 0;
}

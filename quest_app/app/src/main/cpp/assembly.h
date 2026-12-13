// The assembly guide: the real cell's build steps drawn over passthrough, on the real table.
//
// Everything it shows comes from <external files dir>/assembly.bin (foldcell/real_cell/guide_export.py;
// pushed by scripts/xr_assembly.py push, reloaded within 2 s, no restart). The guide runs on the
// headset alone: no Mac needed.
//
// Registration: seat the right controller's handle end in 3-4 counted breadboard holes, holding the
// trigger and tilting the controller about each (a pivot: the point that does not move is solved,
// with the controller's own tip offset). A rigid fit of those points to the holes places the cell;
// the residual is shown in mm and logged. Saved as a Quest spatial anchor when the runtime has
// XR_FB_spatial_entity(+_storage, _query), and in the state file as stage coordinates either way.
//
// Controls while the guide is on (it shows them on its panel):
//   A next step, B back, right stick up/down: step list (A jumps, B closes), right stick left/right:
//   prev/next, right stick click: insertion animation on/off, right trigger (hold, tilt): touch-check
//   or probe, left X: picture on/off, left Y: pin the panel where it is / back to the hand,
//   right B held 1.5 s: register again. Left X + left Y held 1 s: guide on/off (until the options
//   menu calls asm_toggle()).
//
// Files it keeps beside assembly.bin: assembly_state.txt (step, registration, anchor uuid, passed
// checks) and assembly_log.txt (one JSON line per capture, registration and check: the record).
#pragma once

#include <GLES3/gl3.h>
#include <openxr/openxr.h>

struct AsmXr {
    XrInstance instance;
    XrSession session;
    XrSpace stage, view;
    XrSpace grip_space[2];
    XrPath hand[2];
    XrAction trigger, squeeze, stick, primary, secondary, stick_click, haptic;
};

// Instance extensions the guide would like (spatial anchors); main enables the ones the runtime has.
const char* const* asm_wanted_extensions(int* n);
void asm_extension_enabled(const char* name);  // main reports each one it enabled

void asm_init(const char* files_dir, const AsmXr& xr);  // after the session and GL context exist
bool asm_active();
void asm_toggle();
void asm_update(XrTime t);  // once per focused frame, after xrSyncActions
void asm_draw(const float* PV, const float* eye_pos);  // per eye, into the bound framebuffer
void asm_on_event(const XrEventDataBuffer& ev);

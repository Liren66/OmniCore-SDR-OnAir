// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The arithmetic of the interface's movement (app/ui/kit/anim_logic.h): the same movement at any frame rate, a glide that lands on its
// target, a pace that takes the time it is given, an idle frame that cannot finish a movement in one step.
#include "../../app/ui/kit/anim_logic.h"
#include <cmath>
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

static float glideFor(float seconds, float fps) {
    float v = 0;
    const int n = (int)std::lround(seconds * fps);
    for (int i = 0; i < n; i++) v = animlogic::glideStep(v, 1.f, 1.f / fps, 0.05f, 1e-4f);
    return v;
}

int main() {
    // the same glide at 30, 60 and 120 frames a second
    const float a = glideFor(0.1f, 30), b = glideFor(0.1f, 60), c = glideFor(0.1f, 120);
    CHECK(std::fabs(a - b) < 1e-3f && std::fabs(b - c) < 1e-3f, "glide is frame-rate independent: %f %f %f", a, b, c);
    CHECK(std::fabs(b - (1.f - std::exp(-2.f))) < 1e-3f, "after two time constants 86 %%: %f", b);
    CHECK(glideFor(1.f, 60) == 1.f, "a glide lands exactly on its target");
    CHECK(animlogic::glideStep(0.3f, 0.7f, 0.f, 0.05f, 1e-3f) == 0.7f, "no time constant or no time: the target");
    CHECK(animlogic::glideStep(NAN, 0.5f, 0.016f, 0.05f, 1e-3f) == 0.5f, "a lost value starts again at the target");
    // pace: 0 to 1 in the time given, both ways, never past the end
    float t = 0;
    int frames = 0;
    while (t < 1.f && frames < 1000) { t = animlogic::paceStep(t, 1.f, 1.f / 60, 0.16f); frames++; }
    CHECK(frames >= 9 && frames <= 11, "0.16 s at 60 fps is about 10 frames: %d", frames);
    CHECK(animlogic::paceStep(0.95f, 1.f, 0.1f, 0.16f) == 1.f, "pace stops at 1");
    CHECK(animlogic::paceStep(0.05f, 0.f, 0.1f, 0.16f) == 0.f, "pace stops at 0");
    // the first frame after an idle wait counts as a thirtieth of a second, not the half second the loop slept
    CHECK(std::fabs(animlogic::frameDt(0.5f) - 1.f / 30) < 1e-6f, "a long frame is clamped");
    CHECK(animlogic::frameDt(-1.f) == 0.f, "a negative frame time is none");
    CHECK(animlogic::paceStep(0.f, 1.f, animlogic::frameDt(0.5f), 0.16f) < 0.25f, "an idle frame cannot finish a movement");
    // easing: from 0 to 1, rising, faster at the start
    CHECK(animlogic::easeOut(0.f) == 0.f && animlogic::easeOut(1.f) == 1.f, "ease ends");
    CHECK(animlogic::easeOut(0.5f) > 0.5f, "ease out is ahead half way");
    CHECK(animlogic::easeOut(2.f) == 1.f && animlogic::easeOut(-1.f) == 0.f, "ease clamps");
    std::printf(failures ? "anim logic: %d failure(s)\n" : "anim logic: ok\n", failures);
    return failures ? 1 : 0;
}

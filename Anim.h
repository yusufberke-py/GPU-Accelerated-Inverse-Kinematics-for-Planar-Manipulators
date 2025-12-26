#pragma once
#include "Robot.h"

static float animIndex = 0.0f;
static bool animPlaying = false;

struct AnimEvent {
    bool targetClicked = false;
    float targetX = 0;
    float targetY = 0;
    vector<Point2d> path;
};

void AnimInit();
AnimEvent AnimFrame(Angles& angles);

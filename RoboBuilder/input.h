#pragma once

#include "app.h"
#include <windows.h>

LRESULT handleInput(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, AppState* app);

// Confirms the robot panel's Weight box: applies a valid typed number to the
// active robot's weight (invalid/empty text is discarded) and reformats the
// box as "N.NN". Called on Enter / focus loss, and by File > Save so an
// unconfirmed value still gets saved.
void commitWeightEdit(AppState* app);

// Makes the robot panel show app->robotScene after it was replaced from
// outside the Robot editor (Simulation's Load Start): robot picker, Robot Size
// slider, weights, Remove Leg/Body toggles. "robotScale" also becomes the
// live Robot Size.
void showRobotSceneOnPanel(AppState* app, float robotScale);

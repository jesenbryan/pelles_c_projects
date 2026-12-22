#pragma once

#include <windows.h>

void platformInitConsole(void);

// hMenu may be NULL for no menu bar.
HWND platformCreateMainWindow(HINSTANCE hInst, int nShowCmd, WNDPROC wndProc, HMENU hMenu);
void platformSaveWindowPlacement(HWND hwnd);      // Autosave\Window.txt: place + maximized
BOOL platformRestoreWindowPlacement(HWND hwnd);   // FALSE: nothing saved / screen not connected

void platformInitCommonControls(void);

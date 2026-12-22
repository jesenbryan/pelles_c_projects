#define UNICODE
#define _UNICODE

#include <windows.h>
#include "platform_win32.h"
#include <stdio.h>
#include <commctrl.h>

// AllocConsoleWithOptions (Windows 11 24H2+, kernel32) creates the console
// window already minimized, so it never flashes up on the main monitor first.
typedef struct { int mode; BOOL useShowWindow; WORD showWindow; } RbAllocConsoleOptions;
typedef HRESULT (WINAPI *RbAllocConsoleWithOptionsFn)(RbAllocConsoleOptions*, int*);

void platformInitConsole(void)
{
    // Start the console window minimized (it keeps the log; click it in the
    // taskbar to see it). SW_SHOWMINNOACTIVE: no focus taken from the app.
    BOOL created = FALSE;
    RbAllocConsoleWithOptionsFn allocWithOptions = (RbAllocConsoleWithOptionsFn)
        GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "AllocConsoleWithOptions");
    if (allocWithOptions)
    {
        RbAllocConsoleOptions o = { 1 /* ALLOC_CONSOLE_MODE_NEW_WINDOW */, TRUE, SW_SHOWMINNOACTIVE };
        int result = 0;
        created = SUCCEEDED(allocWithOptions(&o, &result)) && GetConsoleWindow() != NULL;
    }
    if (!created)
    {
        AllocConsole();                       // older Windows: shown, then minimized at once
        HWND con = GetConsoleWindow();
        if (con) ShowWindow(con, SW_SHOWMINNOACTIVE);
    }

    if (!freopen("CONOUT$", "w", stdout))
    {
        MessageBox(NULL, L"stdout redirect failed", L"Error", MB_OK);
    }

    if (!freopen("CONOUT$", "w", stderr))
    {
        MessageBox(NULL, L"stderr redirect failed", L"Error", MB_OK);
    }

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    printf("Console initialized\n");
}

void platformInitCommonControls(void)
{
    INITCOMMONCONTROLSEX icc;
    icc.dwSize = sizeof(icc);
    icc.dwICC = ICC_BAR_CLASSES;
    InitCommonControlsEx(&icc);
}

HWND platformCreateMainWindow(HINSTANCE hInst, int nShowCmd, WNDPROC wndProc, HMENU hMenu)
{
    WNDCLASS wc = {0};
    wc.lpfnWndProc = wndProc;
    wc.hInstance = hInst;
    wc.lpszClassName = L"Semni";

    // CS_OWNDC gives this window its own permanent device context instead
    // of a pooled "common" one -- graphics.c's setupOpenGL grabs the DC
    // ONCE at startup (a plain GetDC, never released/re-fetched) and reuses
    // that same handle for every frame's SwapBuffers for the entire life of
    // the app. Without CS_OWNDC, a DC handed out that way is only reliably
    // valid/clip-synced for a single paint cycle -- anything that nudges
    // Windows into recomputing the shared DC pool (and a live window
    // resize is exactly that) can leave the cached handle pointing at a
    // stale clip region that no longer excludes the child controls'
    // current positions, so every subsequent SwapBuffers paints straight
    // over all of them (Save/Home/the robot dropdown/etc.) until
    // something -- e.g. hovering a control, which forces THAT control to
    // repaint itself and resync locally -- papers over it for just that
    // one control. CS_OWNDC makes the DC permanently tied to this window
    // and always clip-accurate, so WS_CLIPCHILDREN below actually holds
    // across a resize instead of only until the next incidental repaint.
    wc.style = CS_OWNDC;

    // Without an explicit class cursor, Windows never resets the cursor
    // on its own when it re-enters this window's client area (the canvas)
    // -- it just leaves whatever cursor was showing before, e.g. the
    // diagonal resize arrow left over from dragging the window border.
    // Setting hCursor here makes Windows restore the normal arrow over
    // the client area automatically (via the default WM_SETCURSOR
    // handling), instead of it getting stuck as the resize icon.
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);

    RegisterClass(&wc);

    // WS_CLIPCHILDREN keeps the OpenGL SwapBuffers calls (which repaint
    // the whole client rect every frame in the render loop) from being
    // drawn on top of child controls like the Save button -- without it,
    // the button's HWND exists and is WS_VISIBLE, but the constant GL
    // repaint of the parent's client area covers it and it never appears.
    HWND hwnd = CreateWindow(
        L"Semni",
        L"RoboBuilder",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN | WS_CLIPSIBLINGS,
        CW_USEDEFAULT, CW_USEDEFAULT,
        800, 600,
        NULL, hMenu,
        hInst, NULL
    );

    if (!platformRestoreWindowPlacement(hwnd))
        ShowWindow(hwnd, nShowCmd);
    return hwnd;
}

// ---- Remember the window's place and state between runs ----
// Autosave\Window.txt (relative, next to the other autosave files of the
// folder the app runs in): "showCmd left top right bottom" of the normal
// (restored) rectangle, as GetWindowPlacement gives it. On start the
// window goes back there, maximized again if it was maximized -- unless
// that rectangle is on no connected monitor (e.g. the second screen is
// missing), then the default position is used.
#define WINDOW_PLACEMENT_PATH "Autosave\\Window.txt"

void platformSaveWindowPlacement(HWND hwnd)
{
    WINDOWPLACEMENT wp = { sizeof(wp) };
    if (!GetWindowPlacement(hwnd, &wp)) return;
    CreateDirectoryA("Autosave", NULL);
    FILE* f = fopen(WINDOW_PLACEMENT_PATH, "w");
    if (!f) return;
    int maximized = (wp.showCmd == SW_SHOWMAXIMIZED)
                 || (wp.showCmd == SW_SHOWMINIMIZED && (wp.flags & WPF_RESTORETOMAXIMIZED));
    fprintf(f, "%d %ld %ld %ld %ld\n", maximized, wp.rcNormalPosition.left, wp.rcNormalPosition.top,
            wp.rcNormalPosition.right, wp.rcNormalPosition.bottom);
    fclose(f);
}

BOOL platformRestoreWindowPlacement(HWND hwnd)
{
    FILE* f = fopen(WINDOW_PLACEMENT_PATH, "r");
    if (!f) return FALSE;
    int maximized = 0;
    long l, t, r, b;
    int n = fscanf(f, "%d %ld %ld %ld %ld", &maximized, &l, &t, &r, &b);
    fclose(f);
    if (n != 5 || r - l < 200 || b - t < 150) return FALSE;
    RECT rc = { l, t, r, b };
    if (!MonitorFromRect(&rc, MONITOR_DEFAULTTONULL)) return FALSE;   // that screen is not connected
    WINDOWPLACEMENT wp = { sizeof(wp) };
    GetWindowPlacement(hwnd, &wp);
    wp.rcNormalPosition = rc;
    wp.showCmd = maximized ? SW_SHOWMAXIMIZED : SW_SHOWNORMAL;
    wp.flags = 0;
    return SetWindowPlacement(hwnd, &wp);
}

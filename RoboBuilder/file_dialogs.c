#undef UNICODE
#undef _UNICODE

#include <windows.h>
#include <commdlg.h>
#include <stdio.h>
#include "file_dialogs.h"

int openFileDialog(char *filename, int maxLen, int defaultFilterIndex)
{
    OPENFILENAMEA ofn;
    ZeroMemory(&ofn, sizeof(ofn));
    filename[0] = '\0';

    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFile = filename;
    ofn.nMaxFile = maxLen;

    ofn.lpstrFilter =
        "Bitmap Files\0*.bmp\0"
        "CSV Files\0*.csv\0"
        "Text Files\0*.txt\0"
        "All Files\0*.*\0";

    ofn.nFilterIndex = defaultFilterIndex;

    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST;

    return GetOpenFileNameA(&ofn);
}

int saveFileDialog(char *filename, int maxLen, const char *defaultExt, int defaultFilterIndex)
{
    OPENFILENAMEA ofn;
    ZeroMemory(&ofn, sizeof(ofn));
    filename[0] = '\0';

    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFile = filename;
    ofn.nMaxFile = maxLen;

    ofn.lpstrFilter =
        "Bitmap Files\0*.bmp\0"
        "CSV Files\0*.csv\0"
        "Text Files\0*.txt\0"
        "All Files\0*.*\0";

    ofn.nFilterIndex = defaultFilterIndex;

    ofn.Flags = OFN_PATHMUSTEXIST | OFN_OVERWRITEPROMPT;

    ofn.lpstrDefExt = defaultExt;

    return GetSaveFileNameA(&ofn);
}

void openFileDialogOrExit(char *filename, int maxLen, int defaultFilterIndex)
{
    if (!openFileDialog(filename, maxLen, defaultFilterIndex)) {
        printf("No input selected\n");
        exit(1);
    }
}

void saveFileDialogOrExit(char *filename, int maxLen, const char *defaultExt, int defaultFilterIndex)
{
    if (!saveFileDialog(filename, maxLen, defaultExt, defaultFilterIndex)) {
        printf("No output selected\n");
        exit(1);
    }
}

// ---- test start files (see file_dialogs.h) ----

static int testStartDialog(HWND owner, const char *folder, char *filename, int maxLen, int saving)
{
    char cwd[MAX_PATH];
    char absFolder[MAX_PATH];
    OPENFILENAMEA ofn;
    int ok;

    GetCurrentDirectoryA(MAX_PATH, cwd);
    if (!GetFullPathNameA(folder, MAX_PATH, absFolder, NULL))
        absFolder[0] = '\0';

    ZeroMemory(&ofn, sizeof(ofn));
    if (!saving)
        filename[0] = '\0';
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFile = filename;
    ofn.nMaxFile = maxLen;
    ofn.lpstrFilter = "Test Start (*.txt)\0*.txt\0All Files\0*.*\0";
    ofn.nFilterIndex = 1;
    ofn.lpstrInitialDir = absFolder;
    ofn.lpstrDefExt = "txt";
    ofn.lpstrTitle = saving ? "Save test start (robot + environment)" : "Load test start (robot + environment)";
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_HIDEREADONLY | OFN_NOCHANGEDIR
              | (saving ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);

    ok = saving ? GetSaveFileNameA(&ofn) : GetOpenFileNameA(&ofn);
    SetCurrentDirectoryA(cwd);   // OFN_NOCHANGEDIR isn't reliable for the open dialog
    return ok ? 1 : 0;
}

int testStartSaveDialog(HWND owner, const char *folder, char *filename, int maxLen)
{
    return testStartDialog(owner, folder, filename, maxLen, 1);
}

int testStartOpenDialog(HWND owner, const char *folder, char *filename, int maxLen)
{
    return testStartDialog(owner, folder, filename, maxLen, 0);
}

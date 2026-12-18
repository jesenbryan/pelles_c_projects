#pragma once

#include <windows.h>

int openFileDialog(char *filename, int maxLen, int defaultFilterIndex);
int saveFileDialog(char *filename, int maxLen, const char *defaultExt, int defaultFilterIndex);

// Test start files (Simulation's Save Start / Load Start, see save.h). Both
// open in "folder" and leave the program's current directory unchanged (the
// autosave and export paths are relative to it). "filename" holds the
// suggested name on entry for the save dialog. Return 1 if a file was picked.
int testStartSaveDialog(HWND owner, const char *folder, char *filename, int maxLen);
int testStartOpenDialog(HWND owner, const char *folder, char *filename, int maxLen);

void openFileDialogOrExit(char *filename, int maxLen, int defaultFilterIndex);
void saveFileDialogOrExit(char *filename, int maxLen, const char *defaultExt, int defaultFilterIndex);

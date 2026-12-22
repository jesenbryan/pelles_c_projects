# TEST COPY ONLY: no console window (log to console.txt), main window opens full screen on monitor 2, never activates.
import sys,re
d=sys.argv[1]
p=d+'/platform_win32.c'; s=open(p,encoding='utf-8',newline='').read()
s=s.replace('AllocConsole();','/* test copy: no console */',1).replace('"AllocConsoleWithOptions"','"NoConsoleInTestCopy"').replace('if (!platformRestoreWindowPlacement(hwnd))','if (1)').replace('"CONOUT$"','"console.txt"').replace('"w", stderr','"a", stderr')
m=re.search(r'HWND hwnd = CreateWindow\(',s); assert m
s=s[:m.start()]+'HWND hwnd = CreateWindowEx(WS_EX_NOACTIVATE | WS_EX_APPWINDOW, '+s[m.end():]
a='ShowWindow(hwnd, nShowCmd);'; assert s.count(a)==1
s=s.replace(a,'{ int x=1920,y=0,w=1920,h=1080; const char* e=getenv("TESTMON"); if(e) sscanf(e,"%d,%d,%d,%d",&x,&y,&w,&h); SetWindowPos(hwnd,HWND_TOP,x+w/8,y+h/8,w*3/4,h*3/4,SWP_NOACTIVATE); ShowWindow(hwnd,SW_SHOWMAXIMIZED); }')
if '#include <stdio.h>' not in s: s=s.replace('\ufeff','',1); s='#include <stdio.h>\r\n'+s
if '#include <stdlib.h>' not in s: s=s.replace('\ufeff','',1); s='#include <stdlib.h>\r\n'+s
open(p,'w',encoding='utf-8',newline='').write(s)
p=d+'/canvas.c'; s=open(p,encoding='utf-8',newline='').read()
i=s.index('static void resetSimulationRunState'); s=s[:i]+'#undef MessageBoxW\r\n#define MessageBoxW(h,t,c,f) (printf("[MSGBOX] %ls\\n",(t)),IDYES)\r\n'+s[i:]
open(p,'w',encoding='utf-8',newline='').write(s)
for f in ('app.h','ui_state.h'):
    p=d+'/'+f; s=open(p,encoding='utf-8',newline='').read()
    s+='\r\n#undef SetFocus\r\n#define SetFocus(h) ((HWND)0)\r\n#undef SetForegroundWindow\r\n#define SetForegroundWindow(h) ((BOOL)0)\r\n'
    open(p,'w',encoding='utf-8',newline='').write(s)
p=d+'/platform_win32.c'; s=open(p,encoding='utf-8',newline='').read()
m=re.search(r'void platformInitConsole\(void\)\s*\{',s)
s=s[:m.start()]+'static LRESULT CALLBACK noActivate(int c, WPARAM w, LPARAM l) { if (c == HCBT_ACTIVATE || c == HCBT_SETFOCUS) return 1; return CallNextHookEx(NULL, c, w, l); }\r\n'+m.group(0)+'\r\n    SetWindowsHookEx(WH_CBT, noActivate, NULL, GetCurrentThreadId());\r\n'+s[m.end():]
open(p,'w',encoding='utf-8',newline='').write(s)

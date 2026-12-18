# Runs the hooked test copy on monitor 2, full screen, without activating it; input only via window messages.
import ctypes as C, subprocess, time, sys
from ctypes import wintypes as W
u=C.windll.user32; u.SetProcessDPIAware()
u.SendMessageW.argtypes=u.PostMessageW.argtypes=[W.HWND,W.UINT,W.WPARAM,W.LPARAM]
u.GetForegroundWindow.restype=W.HWND
d=sys.argv[1]
mons=[]
MP=C.WINFUNCTYPE(W.BOOL,W.HMONITOR,W.HDC,C.POINTER(W.RECT),W.LPARAM)
u.EnumDisplayMonitors(0,0,MP(lambda m,dc,r,l:(mons.append((r[0].left,r[0].top,r[0].right,r[0].bottom)),True)[1]),0)
m=[x for x in mons if x[:2]!=(0,0)]; print('monitors',mons); assert m; m=m[0]
IDS=dict(l.split()[1:3] for l in open(d+'/ui_state.h',encoding='utf-8-sig') if l.startswith('#define ID_'))
fg0=u.GetForegroundWindow(); changes=[]
def pidof(h): p=W.DWORD(); u.GetWindowThreadProcessId(h,C.byref(p)); return p.value
import os
os.environ['TESTMON']='%d,%d,%d,%d'%(m[0],m[1],m[2]-m[0],m[3]-m[1])
si=subprocess.STARTUPINFO(); si.dwFlags=1|4; si.wShowWindow=4; si.dwX=m[0]+50
p=subprocess.Popen([d+'/RoboBuilder.exe'],cwd=d,startupinfo=si)
def wins():
    r=[]
    EP=C.WINFUNCTYPE(W.BOOL,W.HWND,W.LPARAM)
    def cb(h,l):
        if pidof(h)==p.pid and u.IsWindowVisible(h): r.append(h)
        return True
    u.EnumWindows(EP(cb),0); return r
fgw=lambda:(lambda f:(pidof(f)==p.pid))(u.GetForegroundWindow())
t0=time.time(); main=None; stray=0
def watch(sec):
    global main,stray
    e=time.time()+sec
    while time.time()<e:
        for h in wins():
            r=W.RECT(); u.GetWindowRect(h,C.byref(r))
            c=(r.left+r.right)//2
            if c<m[0] or c>=m[2]: 
                stray+=1; u.SetWindowPos(h,0,m[0],m[1],m[2]-m[0],m[3]-m[1],0x14)
            if u.GetMenu(h) and main!=h: main=h
        f=u.GetForegroundWindow()
        if f and pidof(f)==p.pid: changes.append(round(time.time()-t0,2))
        time.sleep(.01)
try:
    watch(2); h=main; r=W.RECT(); u.GetWindowRect(h,C.byref(r)); mx=(bool(u.IsZoomed(h)),(r.left,r.top,r.right,r.bottom)); S=lambda a,w=0,l=0:u.SendMessageW(h,a,w,l); H=0x8000+50
    S(0x111,int(IDS['ID_MODE_SIMULATION'])); watch(.3)
    cx,cy=(m[0]+m[2])//2,(m[1]+m[3])//2
    u.PostMessageW(h,H,4,1); watch(.8)
    for b in wins():   # notice about window size: close it
        if b!=h:
            n=C.create_unicode_buffer(64); u.GetClassNameW(b,n,64); r=W.RECT(); u.GetWindowRect(b,C.byref(r)); print('popup',n.value,r.left)
            if n.value=='#32770': u.PostMessageW(b,0x111,2,0)
    watch(.4)
    for i in range(12): u.PostMessageW(h,0x20A,120<<16,(cy&0xffff)<<16|(cx&0xffff))
    watch(.5); S(H,1); watch(6)
    from PIL import ImageGrab
    ImageGrab.grab(m,all_screens=True).save('live.png')
finally: p.terminate()
print('maximized:', mx)
print('stayed in front:', bool(fg0) and not changes)
print('stray',stray,'test app was foreground at',changes[:5],len(changes))

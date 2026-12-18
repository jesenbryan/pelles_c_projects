import sys
p=sys.argv[1]+'/canvas.c'
s=open(p,encoding='utf-8',newline='').read()
import re
m=re.search(r'\r\n(static )?LRESULT CALLBACK \w+\(HWND hWnd, UINT msg[^{]*\{',s)
hook='''
static void hookDump(void){ FILE* f=fopen("dump.txt","a"); RobotScene* q=&app.robotScene; 
 if(q->activeKind==1) fprintf(f,"R %.9g %.9g %.9g %.9g conv=%d landed=%d\\n",q->rocky.bodyX,q->rocky.bodyY,q->rocky.angle,q->rocky.kneeAngle,rockySettleConverged,gravityWasLanded);
 else if(q->activeKind==0) fprintf(f,"S %.9g %.9g %.9g %.9g %.9g conv=%d landed=%d\\n",q->robot.headX,q->robot.y,q->robot.angle,q->robot.hipAngle,q->robot.kneeAngle,rockySettleConverged,gravityWasLanded);
 else fprintf(f,"T %.9g %.9g %.9g landed=%d\\n",q->stilo.headX,q->stilo.y,q->stilo.angle,gravityWasLanded);
 fclose(f);}
'''
inject='''
 if(msg==WM_APP+50){ switch(wParam){ case 1: autoGravityActive=!autoGravityActive; autoGravityVelocity=0; autoGravityLastTickTime=GetTickCount(); if(autoGravityActive) SetTimer(hWnd,AUTO_GRAVITY_TIMER_ID,SIMULATION_AUTO_GRAVITY_INTERVAL_MS,NULL); else KillTimer(hWnd,AUTO_GRAVITY_TIMER_ID); break;
 case 2: hookDump(); break;
 case 3: { TestStart t; char b[64]; sprintf(b,"t%d.txt",(int)lParam); captureTestStart(&t); saveTestStart(b,&t); freeTestStart(&t);} break;
 case 4: { char b[64]; sprintf(b,"t%d.txt",(int)lParam); loadTestStartFile(hWnd,b);} break;
 case 5: translateActiveRobot(0.0f,(float)lParam/1000.0f); break;
 case 6: if(app.robotScene.activeKind==1) app.robotScene.rocky.angle+=(float)lParam; else if(app.robotScene.activeKind==0) app.robotScene.robot.angle+=(float)lParam; else app.robotScene.stilo.angle+=(float)lParam; break;
 case 7: app.robotScene.activeKind=(RobotKind)lParam; showRobotSceneOnPanel(&app,graphicsGetRobotScale()); break;
 } return 1; }
'''
s=s[:m.start()]+hook.replace('\n','\r\n')+s[m.start():m.end()]+inject.replace('\n','\r\n')+s[m.end():]
open(p,'w',encoding='utf-8',newline='').write(s)

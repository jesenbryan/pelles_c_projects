#include <windows.h>
#include <GL/gl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <math.h>
#include <stddef.h>   // offsetof

#include "save.h"
#include "ui_state.h"  // canvas/points/strokes, for the test start
#include "renderer.h"
#include "config.h"    // For MIN_SHIN_ARC_R/MAX_SHIN_ARC_R/MAX_SHIN_ARC2_CONCAVE_R/MAX_SEMNI_THIGH_ARC_R/MIN_THIGH_ARC_R/ROCKY_EXPORT_SCALE, used by saveRockyAsRobArm/saveSemniAsRobLeg/saveStiloAsRobLeg below

int saveCanvasAsBMP(const char* filename, HWND hwnd, AppState* app)
{
    RECT rect;
    GetClientRect(hwnd, &rect);

    int width = rect.right - rect.left;
    int height = rect.bottom - rect.top;

    if (width <= 0 || height <= 0)
        return 0;

    // BMP rows must be padded out to a multiple of 4 bytes -- telling GL
    // to pack with the same 4-byte alignment means the buffer it fills in
    // is already laid out exactly the way the file needs it
    int rowSize = ((width * 3 + 3) / 4) * 4;
    int dataSize = rowSize * height;

    unsigned char* pixels = (unsigned char*)malloc(dataSize);
    if (!pixels)
        return 0;

    // draw a handle-free version of the scene into the back buffer --
    // nothing here reaches the screen since we never call SwapBuffers,
    // so what's currently displayed (with handles) is untouched
    renderAppForSave(app);
    glFinish();

    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels);

    // glReadPixels' rows run bottom-to-top, which is exactly what a BMP
    // with a positive biHeight expects, so no flipping needed -- just
    // swap each pixel's R and B (GL gives RGB, BMP wants BGR)
    for (int y = 0; y < height; y++)
    {
        unsigned char* row = pixels + y * rowSize;

        for (int x = 0; x < width; x++)
        {
            unsigned char* px = row + x * 3;
            unsigned char tmp = px[0];
            px[0] = px[2];
            px[2] = tmp;
        }
    }

    BITMAPFILEHEADER fileHeader;
    BITMAPINFOHEADER infoHeader;

    ZeroMemory(&fileHeader, sizeof(fileHeader));
    ZeroMemory(&infoHeader, sizeof(infoHeader));

    infoHeader.biSize = sizeof(BITMAPINFOHEADER);
    infoHeader.biWidth = width;
    infoHeader.biHeight = height;
    infoHeader.biPlanes = 1;
    infoHeader.biBitCount = 24;
    infoHeader.biCompression = BI_RGB;
    infoHeader.biSizeImage = dataSize;

    fileHeader.bfType = 0x4D42; // 'BM'
    fileHeader.bfOffBits = sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER);
    fileHeader.bfSize = fileHeader.bfOffBits + dataSize;

    FILE* f = fopen(filename, "wb");
    if (!f)
    {
        free(pixels);
        return 0;
    }

    fwrite(&fileHeader, sizeof(fileHeader), 1, f);
    fwrite(&infoHeader, sizeof(infoHeader), 1, f);
    fwrite(pixels, dataSize, 1, f);

    fclose(f);
    free(pixels);

    // explicitly the ANSI (narrow) API, regardless of whether the project
    // defines UNICODE -- keeps this a plain char* end to end, matching
    // filename's type and plain printf's %s, instead of the wchar_t/char*
    // mismatch that came from GetCurrentDirectory's TCHAR macro silently
    // picking the wide version
    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved canvas as 24-bit BMP in: %s\\%s\n", path, filename);

    return 1;
}

int saveRobotAsEquations(const char* filename, AppState* app)
{
    FILE* f = fopen(filename, "w");
    if (!f)
        return 0;

    Semni* robot = &app->robotScene.robot;

    // BODY - Head Circle
    fprintf(f, "HEAD_X=%.6f\n", robot->headX);
    fprintf(f, "HEAD_Y=%.6f\n", robot->y);
    fprintf(f, "HEAD_RADIUS=%.6f\n", robot->headRadius);

    // BODY - Butt Circle
    fprintf(f, "BUTT_X=%.6f\n", robot->buttX);
    fprintf(f, "BUTT_Y=%.6f\n", robot->y);
    fprintf(f, "BUTT_RADIUS=%.6f\n", robot->buttRadius);

    // BODY - Seam Arcs
    fprintf(f, "SEAM_ARC1_ANGLE=%.6f\n", robot->seamArc1Angle);
    fprintf(f, "SEAM_ARC2_ANGLE=%.6f\n", robot->seamArc2Angle);

    // HIP Joint
    fprintf(f, "HIP_X=%.6f\n", robot->innerCircle.x);
    fprintf(f, "HIP_Y=%.6f\n", robot->innerCircle.y);
    fprintf(f, "HIP_RADIUS=%.6f\n", robot->innerRadius);
    fprintf(f, "HIP_ANGLE=%.6f\n", robot->hipAngle);

    // THIGH - Knee Circle
    fprintf(f, "KNEE_X=%.6f\n", robot->kneeCircle.x);
    fprintf(f, "KNEE_Y=%.6f\n", robot->kneeCircle.y);
    fprintf(f, "KNEE_RADIUS=%.6f\n", robot->kneeRadius);
    fprintf(f, "KNEE_ANGLE=%.6f\n", robot->kneeAngle);

    // THIGH - Arcs
    fprintf(f, "THIGH_ARC1_ANGLE=%.6f\n", robot->thighArc1Angle);
    fprintf(f, "THIGH_ARC2_ANGLE=%.6f\n", robot->thighArc2Angle);

    // SHIN - Foot Circle
    fprintf(f, "FOOT_X=%.6f\n", robot->footCircle.x);
    fprintf(f, "FOOT_Y=%.6f\n", robot->footCircle.y);
    fprintf(f, "FOOT_RADIUS=%.6f\n", robot->footRadius);

    // SHIN - Arcs
    fprintf(f, "SHIN_ARC1_ANGLE=%.6f\n", robot->shinArc1Angle);
    fprintf(f, "SHIN_ARC2_ANGLE=%.6f\n", robot->shinArc2Angle);

    // BODY - Whole
    fprintf(f, "BODY_ANGLE=%.6f\n", robot->angle);

    fclose(f);

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved robot equations as TXT in: %s\\%s\n", path, filename);

    return 1;
}

int saveRockyAsEquations(const char* filename, AppState* app)
{
    FILE* f = fopen(filename, "w");
    if (!f)
        return 0;

    Rocky* r = &app->robotScene.rocky;

    // BODY - Rectangle
    fprintf(f, "BODY_X=%.6f\n", r->bodyX);
    fprintf(f, "BODY_Y=%.6f\n", r->bodyY);
    fprintf(f, "BODY_HALF_WIDTH=%.6f\n", r->bodyHalfWidth);
    fprintf(f, "BODY_HALF_HEIGHT=%.6f\n", r->bodyHalfHeight);
    fprintf(f, "BODY_ANGLE=%.6f\n", r->angle);

    // LEG - Knee Circle
    fprintf(f, "KNEE_X=%.6f\n", r->kneeCircle.x);
    fprintf(f, "KNEE_Y=%.6f\n", r->kneeCircle.y);
    fprintf(f, "KNEE_RADIUS=%.6f\n", r->kneeRadius);
    fprintf(f, "KNEE_ANGLE=%.6f\n", r->kneeAngle);

    // LEG - Foot Circle
    fprintf(f, "FOOT_X=%.6f\n", r->footCircle.x);
    fprintf(f, "FOOT_Y=%.6f\n", r->footCircle.y);
    fprintf(f, "FOOT_RADIUS=%.6f\n", r->footRadius);

    // LEG - Shin Arcs
    fprintf(f, "SHIN_ARC1_ANGLE=%.6f\n", r->shinArc1Angle);
    fprintf(f, "SHIN_ARC2_ANGLE=%.6f\n", r->shinArc2Angle);

    fclose(f);

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved Rocky equations as TXT in: %s\\%s\n", path, filename);

    return 1;
}

int saveStiloAsEquations(const char* filename, AppState* app)
{
    FILE* f = fopen(filename, "w");
    if (!f)
        return 0;

    Stilo* s = &app->robotScene.stilo;

    // BODY - Head Circle
    fprintf(f, "HEAD_X=%.6f\n", s->headX);
    fprintf(f, "HEAD_Y=%.6f\n", s->y);
    fprintf(f, "HEAD_RADIUS=%.6f\n", s->headRadius);

    // BODY - Butt Circle
    fprintf(f, "BUTT_X=%.6f\n", s->buttX);
    fprintf(f, "BUTT_Y=%.6f\n", s->y);
    fprintf(f, "BUTT_RADIUS=%.6f\n", s->buttRadius);

    // BODY - Seam Arcs
    fprintf(f, "SEAM_ARC1_ANGLE=%.6f\n", s->seamArc1Angle);
    fprintf(f, "SEAM_ARC2_ANGLE=%.6f\n", s->seamArc2Angle);

    // LEG 1 - Hip Joint
    fprintf(f, "HIP1_X=%.6f\n", s->hip1Circle.x);
    fprintf(f, "HIP1_Y=%.6f\n", s->hip1Circle.y);
    fprintf(f, "HIP1_RADIUS=%.6f\n", s->hip1Radius);
    fprintf(f, "HIP1_ANGLE=%.6f\n", s->hip1Angle);

    // LEG 1 - Feet Circle (Stilo now has just a hip->feet chain per leg,
    // no knee/shin/foot sub-stage any more -- see app.h's Stilo comment)
    fprintf(f, "FEET1_X=%.6f\n", s->feet1Circle.x);
    fprintf(f, "FEET1_Y=%.6f\n", s->feet1Circle.y);
    fprintf(f, "FEET1_RADIUS=%.6f\n", s->feet1Radius);

    // LEG 1 - Thigh Arcs (hip1-to-feet1)
    fprintf(f, "THIGH1_ARC1_ANGLE=%.6f\n", s->thigh1Arc1Angle);
    fprintf(f, "THIGH1_ARC2_ANGLE=%.6f\n", s->thigh1Arc2Angle);

    // BODY - Whole
    fprintf(f, "BODY_ANGLE=%.6f\n", s->angle);

    // ---- leg 2 -- same fields as leg 1 above, HIP2_/FEET2_/THIGH2_-
    // prefixed keys so they can't collide with leg 1's (see app.h's Stilo
    // comment). No leg-2 equivalent of the torso keys (HEAD_*/BUTT_*/
    // SEAM_ARC*/BODY_ANGLE) -- both legs share the one torso, already
    // written above.
    fprintf(f, "HIP2_X=%.6f\n", s->hip2Circle.x);
    fprintf(f, "HIP2_Y=%.6f\n", s->hip2Circle.y);
    fprintf(f, "HIP2_RADIUS=%.6f\n", s->hip2Radius);
    fprintf(f, "HIP2_ANGLE=%.6f\n", s->hip2Angle);

    fprintf(f, "FEET2_X=%.6f\n", s->feet2Circle.x);
    fprintf(f, "FEET2_Y=%.6f\n", s->feet2Circle.y);
    fprintf(f, "FEET2_RADIUS=%.6f\n", s->feet2Radius);

    fprintf(f, "THIGH2_ARC1_ANGLE=%.6f\n", s->thigh2Arc1Angle);
    fprintf(f, "THIGH2_ARC2_ANGLE=%.6f\n", s->thigh2Arc2Angle);

    fclose(f);

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved Stilo equations as TXT in: %s\\%s\n", path, filename);

    return 1;
}

// ---- pose file loaders (read back what save*AsEquations wrote) ----

int loadRobotPoseFromFile(const char* filename, Semni* out)
{
    FILE* f = fopen(filename, "r");
    if (!f)
        return 0;

    char line[128];
    char key[64];
    float value;

    while (fgets(line, sizeof(line), f))
    {
        if (sscanf(line, "%63[^=]=%f", key, &value) != 2)
            continue;

        if      (strcmp(key, "HEAD_X") == 0) out->headX = value;
        else if (strcmp(key, "HEAD_Y") == 0) out->y = value;
        else if (strcmp(key, "HEAD_RADIUS") == 0) out->headRadius = value;
        else if (strcmp(key, "BUTT_X") == 0) out->buttX = value;
        else if (strcmp(key, "BUTT_Y") == 0) out->y = value; // same field as HEAD_Y -- both restate Semni's one shared body Y
        else if (strcmp(key, "BUTT_RADIUS") == 0) out->buttRadius = value;
        else if (strcmp(key, "SEAM_ARC1_ANGLE") == 0) out->seamArc1Angle = value;
        else if (strcmp(key, "SEAM_ARC2_ANGLE") == 0) out->seamArc2Angle = value;
        else if (strcmp(key, "HIP_X") == 0) out->innerCircle.x = value;
        else if (strcmp(key, "HIP_Y") == 0) out->innerCircle.y = value;
        else if (strcmp(key, "HIP_RADIUS") == 0) out->innerRadius = value;
        else if (strcmp(key, "HIP_ANGLE") == 0) out->hipAngle = value;
        else if (strcmp(key, "KNEE_X") == 0) out->kneeCircle.x = value;
        else if (strcmp(key, "KNEE_Y") == 0) out->kneeCircle.y = value;
        else if (strcmp(key, "KNEE_RADIUS") == 0) out->kneeRadius = value;
        else if (strcmp(key, "KNEE_ANGLE") == 0) out->kneeAngle = value;
        else if (strcmp(key, "THIGH_ARC1_ANGLE") == 0) out->thighArc1Angle = value;
        else if (strcmp(key, "THIGH_ARC2_ANGLE") == 0) out->thighArc2Angle = value;
        else if (strcmp(key, "FOOT_X") == 0) out->footCircle.x = value;
        else if (strcmp(key, "FOOT_Y") == 0) out->footCircle.y = value;
        else if (strcmp(key, "FOOT_RADIUS") == 0) out->footRadius = value;
        // ANKLE_* is the old key name (from before the ankle->foot rename) --
        // accepted here too so pose files already saved to disk under the
        // old name still load correctly. Only FOOT_* is ever written now.
        else if (strcmp(key, "ANKLE_X") == 0) out->footCircle.x = value;
        else if (strcmp(key, "ANKLE_Y") == 0) out->footCircle.y = value;
        else if (strcmp(key, "ANKLE_RADIUS") == 0) out->footRadius = value;
        else if (strcmp(key, "SHIN_ARC1_ANGLE") == 0) out->shinArc1Angle = value;
        else if (strcmp(key, "SHIN_ARC2_ANGLE") == 0) out->shinArc2Angle = value;
        else if (strcmp(key, "BODY_ANGLE") == 0) out->angle = value;
    }

    fclose(f);
    CLEAR_SEMNI_ARC_INTENTS(out);   // angles were just overwritten from the file: they are the new intent
    return 1;
}

int loadRockyPoseFromFile(const char* filename, Rocky* out)
{
    FILE* f = fopen(filename, "r");
    if (!f)
        return 0;

    char line[128];
    char key[64];
    float value;

    while (fgets(line, sizeof(line), f))
    {
        if (sscanf(line, "%63[^=]=%f", key, &value) != 2)
            continue;

        if      (strcmp(key, "BODY_X") == 0) out->bodyX = value;
        else if (strcmp(key, "BODY_Y") == 0) out->bodyY = value;
        else if (strcmp(key, "BODY_HALF_WIDTH") == 0) out->bodyHalfWidth = value;
        else if (strcmp(key, "BODY_HALF_HEIGHT") == 0) out->bodyHalfHeight = value;
        else if (strcmp(key, "BODY_ANGLE") == 0) out->angle = value;
        else if (strcmp(key, "KNEE_X") == 0) out->kneeCircle.x = value;
        else if (strcmp(key, "KNEE_Y") == 0) out->kneeCircle.y = value;
        else if (strcmp(key, "KNEE_RADIUS") == 0) out->kneeRadius = value;
        else if (strcmp(key, "KNEE_ANGLE") == 0) out->kneeAngle = value;
        else if (strcmp(key, "FOOT_X") == 0) out->footCircle.x = value;
        else if (strcmp(key, "FOOT_Y") == 0) out->footCircle.y = value;
        else if (strcmp(key, "FOOT_RADIUS") == 0) out->footRadius = value;
        // legacy key name, see loadRobotPoseFromFile's comment above
        else if (strcmp(key, "ANKLE_X") == 0) out->footCircle.x = value;
        else if (strcmp(key, "ANKLE_Y") == 0) out->footCircle.y = value;
        else if (strcmp(key, "ANKLE_RADIUS") == 0) out->footRadius = value;
        else if (strcmp(key, "SHIN_ARC1_ANGLE") == 0) out->shinArc1Angle = value;
        else if (strcmp(key, "SHIN_ARC2_ANGLE") == 0) out->shinArc2Angle = value;
    }

    fclose(f);
    CLEAR_ROCKY_ARC_INTENTS(out);   // see loadRobotPoseFromFile
    return 1;
}

int loadStiloPoseFromFile(const char* filename, Stilo* out)
{
    FILE* f = fopen(filename, "r");
    if (!f)
        return 0;

    char line[128];
    char key[64];
    float value;

    while (fgets(line, sizeof(line), f))
    {
        if (sscanf(line, "%63[^=]=%f", key, &value) != 2)
            continue;

        if      (strcmp(key, "HEAD_X") == 0) out->headX = value;
        else if (strcmp(key, "HEAD_Y") == 0) out->y = value;
        else if (strcmp(key, "HEAD_RADIUS") == 0) out->headRadius = value;
        else if (strcmp(key, "BUTT_X") == 0) out->buttX = value;
        else if (strcmp(key, "BUTT_Y") == 0) out->y = value; // same field as HEAD_Y -- both restate Stilo's one shared body Y
        else if (strcmp(key, "BUTT_RADIUS") == 0) out->buttRadius = value;
        else if (strcmp(key, "SEAM_ARC1_ANGLE") == 0) out->seamArc1Angle = value;
        else if (strcmp(key, "SEAM_ARC2_ANGLE") == 0) out->seamArc2Angle = value;
        else if (strcmp(key, "HIP1_X") == 0) out->hip1Circle.x = value;
        else if (strcmp(key, "HIP1_Y") == 0) out->hip1Circle.y = value;
        else if (strcmp(key, "HIP1_RADIUS") == 0) out->hip1Radius = value;
        else if (strcmp(key, "HIP1_ANGLE") == 0) out->hip1Angle = value;
        else if (strcmp(key, "FEET1_X") == 0) out->feet1Circle.x = value;
        else if (strcmp(key, "FEET1_Y") == 0) out->feet1Circle.y = value;
        else if (strcmp(key, "FEET1_RADIUS") == 0) out->feet1Radius = value;
        else if (strcmp(key, "THIGH1_ARC1_ANGLE") == 0) out->thigh1Arc1Angle = value;
        else if (strcmp(key, "THIGH1_ARC2_ANGLE") == 0) out->thigh1Arc2Angle = value;
        // legacy key names, from before this leg was renumbered/renamed
        // (hip->HIP1, knee->FEET1, thighArc->THIGH1_ARC) -- accepted here
        // as pure renames since they describe the exact same joint at the
        // exact same position, so an older pose file saved under the old
        // names still loads correctly.
        else if (strcmp(key, "HIP_X") == 0) out->hip1Circle.x = value;
        else if (strcmp(key, "HIP_Y") == 0) out->hip1Circle.y = value;
        else if (strcmp(key, "HIP_RADIUS") == 0) out->hip1Radius = value;
        else if (strcmp(key, "HIP_ANGLE") == 0) out->hip1Angle = value;
        else if (strcmp(key, "KNEE_X") == 0) out->feet1Circle.x = value;
        else if (strcmp(key, "KNEE_Y") == 0) out->feet1Circle.y = value;
        else if (strcmp(key, "KNEE_RADIUS") == 0) out->feet1Radius = value;
        else if (strcmp(key, "THIGH_ARC1_ANGLE") == 0) out->thigh1Arc1Angle = value;
        else if (strcmp(key, "THIGH_ARC2_ANGLE") == 0) out->thigh1Arc2Angle = value;
        // FOOT_*/ANKLE_*/SHIN_ARC*_ANGLE/KNEE_ANGLE (old keys describing the
        // now-deleted knee-to-foot stage) are deliberately NOT accepted --
        // same reasoning as loadRobotPoseFromFile's own comment on
        // LEG_ARC1_ANGLE: FOOT_X described a joint one stage further out
        // than the new FEET1 (which is where KNEE used to sit), so
        // reinterpreting it would misplace the leg's end instead of
        // preserving it. Any pose file saved under the old hip->knee->foot
        // Stilo needs to be re-saved from scratch under the new structure.
        else if (strcmp(key, "BODY_ANGLE") == 0) out->angle = value;
        // ---- leg 2 -- same HIP2_/FEET2_/THIGH2_-prefixed keys
        // saveStiloAsEquations writes above. An older pose file saved
        // before leg 2 existed simply has none of these keys, so
        // out->hip2Circle/etc is left whatever it already was (zero on a
        // fresh launch) -- same "seed the hardcoded default first, then
        // load on top" fix input.c's ID_STANDING_POSITION_BUTTON/
        // ID_HOME_POSITION_BUTTON already apply for exactly this reason.
        else if (strcmp(key, "HIP2_X") == 0) out->hip2Circle.x = value;
        else if (strcmp(key, "HIP2_Y") == 0) out->hip2Circle.y = value;
        else if (strcmp(key, "HIP2_RADIUS") == 0) out->hip2Radius = value;
        else if (strcmp(key, "HIP2_ANGLE") == 0) out->hip2Angle = value;
        else if (strcmp(key, "FEET2_X") == 0) out->feet2Circle.x = value;
        else if (strcmp(key, "FEET2_Y") == 0) out->feet2Circle.y = value;
        else if (strcmp(key, "FEET2_RADIUS") == 0) out->feet2Radius = value;
        else if (strcmp(key, "THIGH2_ARC1_ANGLE") == 0) out->thigh2Arc1Angle = value;
        else if (strcmp(key, "THIGH2_ARC2_ANGLE") == 0) out->thigh2Arc2Angle = value;
        // legacy LEG2_-prefixed key names, same rename reasoning as leg 1's
        // HIP_*/KNEE_*/THIGH_ARC* aliases above
        else if (strcmp(key, "LEG2_HIP_X") == 0) out->hip2Circle.x = value;
        else if (strcmp(key, "LEG2_HIP_Y") == 0) out->hip2Circle.y = value;
        else if (strcmp(key, "LEG2_HIP_RADIUS") == 0) out->hip2Radius = value;
        else if (strcmp(key, "LEG2_HIP_ANGLE") == 0) out->hip2Angle = value;
        else if (strcmp(key, "LEG2_KNEE_X") == 0) out->feet2Circle.x = value;
        else if (strcmp(key, "LEG2_KNEE_Y") == 0) out->feet2Circle.y = value;
        else if (strcmp(key, "LEG2_KNEE_RADIUS") == 0) out->feet2Radius = value;
        else if (strcmp(key, "LEG2_THIGH_ARC1_ANGLE") == 0) out->thigh2Arc1Angle = value;
        else if (strcmp(key, "LEG2_THIGH_ARC2_ANGLE") == 0) out->thigh2Arc2Angle = value;
        // LEG2_FOOT_*/LEG2_SHIN_ARC*_ANGLE/LEG2_KNEE_ANGLE dropped for the
        // same reason as leg 1's FOOT_*/SHIN_ARC*_ANGLE/KNEE_ANGLE above.
    }

    fclose(f);
    CLEAR_STILO_ARC_INTENTS(out);   // see loadRobotPoseFromFile
    return 1;
}

// ---- Rob.txt / Arm.txt export (Rocky only) ----
//
// A completely separate export format from the KEY=value save*AsEquations/
// load*PoseFromFile round-trip above -- built for an external consumer that
// wants: a mass center + weight, the shared joint the two files attach at,
// and the shape's own parts as a list of (start, end, center) point
// triples. Rob.txt is Rocky's rectangular body (4 straight edges). Arm.txt
// is its single leg (kneeCircle -> 2 shin fillets -> footCircle), written
// as 4 segments tracing the leg's trimmed outline as ONE continuous closed
// loop: the knee circle's own visible arc, a shin fillet connector, the
// foot circle's own visible arc, and the other shin fillet connector --
// see the Arm.txt block's own comment below. (A 6-segment version -- both
// circles written in full, split into 2 arcs apiece, plus the 2
// connectors -- was tried in between; this 4-segment outline is simpler
// and is what's wanted for now.)
//
// The two files do NOT share one frame -- each uses whatever origin is
// natural for its own shape, and the "joint location" line says where the
// shared attach point (kneeCircle) falls within THAT shape's own frame
// (this is what actually reunites them -- an external assembler translates
// Arm.txt by Rob.txt's stated joint offset). Confirmed against a real
// reference Rob.txt: its rectangle ran x:[0,0.825] y:[0,3.25] with a
// NON-zero joint line, i.e. Rob.txt's origin is the rectangle's own
// bottom-left corner, not the joint -- an earlier version of this function
// wrongly used kneeCircle as the origin for BOTH files (so Rob.txt's joint
// line was always "0 0"), which doesn't match. Arm.txt's own convention is
// unchanged and still matches its own original reference example: origin
// AT the joint (kneeCircle), so ITS joint line is trivially "0 0" -- that
// one's a leg, and the joint is simply the one natural reference point for
// an irregular arc shape the way a corner is for a rectangle.
//
// Both files' lengths are scaled by config.h's ROCKY_EXPORT_SCALE right
// before writing -- an empirically-calibrated factor for this specific
// external consumer's own unit system, NOT millimeters (MM_PER_WORLD_UNIT
// is a different, unrelated constant used elsewhere, e.g. input.c's
// on-screen size readout). See ROCKY_EXPORT_SCALE's own comment for the
// calibration. Applied identically to both files since they share one
// joint/unit system by construction. Like saveRockyAsEquations above,
// this uses Rocky's RAW local (pre-whole-body-angle, pre-kneeAngle)
// fields, not the current on-screen rotated pose -- same convention the
// rest of this file already follows.
//
// Straight edges (Rob.txt's 4 rectangle sides) are written in the exact
// same "start, end, center" shape as a circular arc, just with a degenerate
// "center" -- the midpoint of the edge. Since every rectangle edge here is
// axis-aligned (this frame is pre-rotation), that midpoint always shares
// an X (vertical edge) or a Y (horizontal edge) with both endpoints, which
// is what tells the consumer "this one's a straight line, not a circle".
// Edge order/direction matches the reference Rob.txt too: left edge
// (bottom-left -> top-left), top edge, right edge (going back down),
// bottom edge -- a CCW traversal starting by going up the left side.

#define ROB_ARM_ARC_SAMPLES 48   // per-arc polygon subdivision count, for the approximate centroid below only -- doesn't affect the exact start/end/center values written to Arm.txt

typedef struct { PointF start, end, center; } RobArmSegment;

// Angle (degrees) of "p" around "center", atan2 convention -- same as
// circleEdge's own angle parameter.
static float robArmAngleAroundDeg(PointF center, PointF p)
{
    return atan2f(p.y - center.y, p.x - center.x) * 180.0f / 3.1415926f;
}

static float robArmWrap360(float deg)
{
    float d = fmodf(deg, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d;
}

// Appends ROB_ARM_ARC_SAMPLES+1 points (from "start" to "end" inclusive)
// tracing the circle (center, implied by start's own distance to it) into
// "out", resolving the start/end direction ambiguity via a known third
// point ("mid") the arc must pass through -- the same "near"/bulge point
// drawRockyLeg already computes for shin1/shin2 (shin1NearLocal/
// shin2NearLocal) via circleTowardPoint(fillet, axisMidLocal). Used for
// the two shin fillet arcs, where that bulge point is already at hand.
int robArmSampleArcThroughMid(PointF center, PointF start, PointF mid, PointF end, int steps, PointF* out)
{
    float r = sqrtf((start.x - center.x) * (start.x - center.x) + (start.y - center.y) * (start.y - center.y));
    float a0 = robArmAngleAroundDeg(center, start);
    float am = robArmWrap360(robArmAngleAroundDeg(center, mid) - a0);
    float a2 = robArmWrap360(robArmAngleAroundDeg(center, end) - a0);

    // if the mid point is reached before the end point while sweeping in
    // the increasing-angle direction, that's the right direction; if the
    // end point comes first, the true arc must instead sweep the other
    // (decreasing-angle) way around
    float sweep = (am <= a2) ? a2 : (a2 - 360.0f);

    for (int i = 0; i <= steps; i++)
    {
        float t = (float)i / (float)steps;
        float a = (a0 + sweep * t) * 3.1415926f / 180.0f;
        out[i].x = center.x + cosf(a) * r;
        out[i].y = center.y + sinf(a) * r;
    }
    return steps + 1;
}

// Same idea as robArmSampleArcThroughMid, but for an arc where only the two
// endpoints are known -- used for the knee/foot circle's OWN boundary arc
// (the portion of that circle not covered by either shin fillet), which
// drawRockyLeg never needs a "mid" point for since it always draws the
// full circle instead (see drawCircle(kneeWorld,...)/drawCircle(footWorld,
// ...)). Between the two possible arcs linking "start" and "end", picks
// whichever one bulges AWAY from "otherCenter" (the other circle in the
// knee/foot pair) -- the visible/outer side of a two-circle-plus-fillets
// leg silhouette like Rocky's is always the one facing away from the other
// circle, never the one tucked in toward it.
int robArmSampleArcAwayFrom(PointF center, PointF start, PointF end, PointF otherCenter, int steps, PointF* out)
{
    float r = sqrtf((start.x - center.x) * (start.x - center.x) + (start.y - center.y) * (start.y - center.y));
    float a0 = robArmAngleAroundDeg(center, start);
    float a2 = robArmWrap360(robArmAngleAroundDeg(center, end) - a0);

    float sweepShort = a2;          // increasing-angle candidate, 0..360
    float sweepLong = a2 - 360.0f;  // the other way around, -360..0

    float midShortRad = (a0 + sweepShort * 0.5f) * 3.1415926f / 180.0f;
    float midLongRad = (a0 + sweepLong * 0.5f) * 3.1415926f / 180.0f;

    PointF pShort = { center.x + r * cosf(midShortRad), center.y + r * sinf(midShortRad) };
    PointF pLong = { center.x + r * cosf(midLongRad), center.y + r * sinf(midLongRad) };

    float dShort = (pShort.x - otherCenter.x) * (pShort.x - otherCenter.x) + (pShort.y - otherCenter.y) * (pShort.y - otherCenter.y);
    float dLong = (pLong.x - otherCenter.x) * (pLong.x - otherCenter.x) + (pLong.y - otherCenter.y) * (pLong.y - otherCenter.y);

    float sweep = (dShort >= dLong) ? sweepShort : sweepLong;

    for (int i = 0; i <= steps; i++)
    {
        float t = (float)i / (float)steps;
        float a = (a0 + sweep * t) * 3.1415926f / 180.0f;
        out[i].x = center.x + cosf(a) * r;
        out[i].y = center.y + sinf(a) * r;
    }
    return steps + 1;
}

// Standard shoelace-formula polygon centroid, applied to the fine polygon
// approximation of the leg outline the two sample functions above build --
// an APPROXIMATION of the true area-weighted centroid (exact only in the
// limit of infinite samples), which is what saveRockyAsRobArm's mass
// center is meant to be: there's no material/density model in this editor
// to compute a true one from. Consecutive arcs sharing an endpoint just
// contribute a duplicate point, which the shoelace sum treats as a
// zero-area sliver -- harmless, so callers don't need to de-duplicate.
PointF robArmPolygonCentroid(PointF* pts, int n)
{
    float area = 0.0f, cx = 0.0f, cy = 0.0f;

    for (int i = 0; i < n; i++)
    {
        PointF p0 = pts[i];
        PointF p1 = pts[(i + 1) % n];
        float cross = p0.x * p1.y - p1.x * p0.y;
        area += cross;
        cx += (p0.x + p1.x) * cross;
        cy += (p0.y + p1.y) * cross;
    }

    area *= 0.5f;

    if (fabsf(area) < 1e-9f)
    {
        // degenerate (near-zero-area) shape -- fall back to the plain
        // average of the sample points rather than dividing by ~0
        PointF fallback = { 0.0f, 0.0f };
        for (int i = 0; i < n; i++)
        {
            fallback.x += pts[i].x;
            fallback.y += pts[i].y;
        }
        fallback.x /= (float)n;
        fallback.y /= (float)n;
        return fallback;
    }

    cx /= (6.0f * area);
    cy /= (6.0f * area);

    return (PointF){ cx, cy };
}

int saveRockyAsRobArm(AppState* app)
{
    Rocky* r = &app->robotScene.rocky;

    // Effective Body Wt/Leg Wt, shared by BOTH files below -- Rob.txt's
    // own combined mass-center blend AND (new) Arm.txt's own leg-only
    // mass share both need "what fraction of the total is the leg,"
    // computed the exact same way, so it's done once here instead of
    // twice. Falls back to an even 50/50 split (never a pure-rectangle
    // point, never a divide-by-zero) whenever both weights are ~0 --
    // same fallback renderer.c's computeRockyMassCenterWorld uses, so an
    // export taken while the fields happen to read 0/0 still matches
    // what's drawn on screen.
    float rockyBw = r->bodyWeight;
    float rockyLw = r->legWeight;
    float rockyTotalWeight = rockyBw + rockyLw;
    if (rockyTotalWeight <= 1e-6f)
    {
        rockyBw = 0.5f;
        rockyLw = 0.5f;
        rockyTotalWeight = 1.0f;
    }

    // Both files go in one RockyExport folder alongside rocky.bmp/
    // rocky.txt (see canvas.c's File > Save handler (ID_SAVE), which
    // creates this same folder before calling this function) -- also created here so this
    // function is self-contained if it's ever called from anywhere else.
    // A no-op once the folder already exists (CreateDirectoryA returns
    // FALSE, GetLastError() == ERROR_ALREADY_EXISTS), safe to ignore.
    CreateDirectoryA("RockyExport", NULL);

    // shared attach point -- Arm.txt's own local (0,0) (see this section's
    // top comment: Arm.txt, unlike Rob.txt below, IS joint-centered)
    PointF joint = r->kneeCircle;

    // ---- leg geometry + centroid, computed FIRST ----
    //
    // Needed before Rob.txt below can be written: Rob.txt's own mass
    // center is the combined body+leg system's center of mass (weighted
    // by bodyWeight/legWeight), not just the rectangle's own centroid --
    // confirmed against a real reference Rob.txt, whose mass center sat
    // well below the rectangle's true geometric center (close to the
    // joint, i.e. pulled toward the leg), which a rectangle-only centroid
    // can never produce on its own.
    //
    // exact same fillet/tangent-point construction drawRockyLeg uses to
    // render this leg (renderer.c) -- kept in sync with that so this
    // export always matches what's actually on screen
    PointF axisMidLocal = { (r->kneeCircle.x + r->footCircle.x) * 0.5f, (r->kneeCircle.y + r->footCircle.y) * 0.5f };

    Fillet shin1Fillet = filletFromAttachAngle(r->kneeCircle, r->kneeRadius, r->footCircle, r->footRadius, r->shinArc1Angle, MIN_SHIN_ARC_R, MAX_SHIN_ARC_R);
    PointF shin1KneeTangent = circleEdge(r->kneeCircle, r->kneeRadius, r->shinArc1Angle);
    PointF shin1FootTangent = internalTangentPoint(shin1Fillet.center, shin1Fillet.radius, r->footCircle, r->footRadius);
    PointF shin1Mid = circleTowardPoint(shin1Fillet.center, shin1Fillet.radius, axisMidLocal);

    Fillet shin2Fillet = filletFromAttachAngleConcave(r->kneeCircle, r->kneeRadius, r->footCircle, r->footRadius, r->shinArc2Angle, MIN_SHIN_ARC_R, MAX_SHIN_ARC2_CONCAVE_R);
    PointF shin2KneeTangent = circleEdge(r->kneeCircle, r->kneeRadius, r->shinArc2Angle);
    PointF shin2FootTangent = circleTowardPoint(shin2Fillet.center, shin2Fillet.radius, r->footCircle);
    PointF shin2Mid = circleTowardPoint(shin2Fillet.center, shin2Fillet.radius, axisMidLocal);

    // fine polygon approximation of the leg's true trimmed-outline
    // silhouette (the union of the 2 full circles + 2 fillets Arm.txt
    // below lists separately) -- purely for the approximate centroid,
    // independent of Arm.txt's own 6-segment written representation
    PointF poly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
    int polyN = 0;
    polyN += robArmSampleArcThroughMid(shin1Fillet.center, shin1KneeTangent, shin1Mid, shin1FootTangent, ROB_ARM_ARC_SAMPLES, poly + polyN);
    polyN += robArmSampleArcAwayFrom(r->footCircle, shin1FootTangent, shin2FootTangent, r->kneeCircle, ROB_ARM_ARC_SAMPLES, poly + polyN);
    polyN += robArmSampleArcThroughMid(shin2Fillet.center, shin2FootTangent, shin2Mid, shin2KneeTangent, ROB_ARM_ARC_SAMPLES, poly + polyN);
    polyN += robArmSampleArcAwayFrom(r->kneeCircle, shin2KneeTangent, shin1KneeTangent, r->footCircle, ROB_ARM_ARC_SAMPLES, poly + polyN);

    PointF legCentroidWorld = robArmPolygonCentroid(poly, polyN);
    // leg's own centroid relative to the joint -- this IS what Arm.txt
    // writes as its own mass center below, unchanged from before
    PointF legCentroidRelJoint = { legCentroidWorld.x - joint.x, legCentroidWorld.y - joint.y };

    // ---- Rob.txt: rectangular body ----
    //
    // Origin is the rectangle's own bottom-left corner (see this section's
    // top comment) -- NOT the joint. jointInRob is the knee's real,
    // generally-non-zero position in that corner-relative frame; the
    // rectangle's own corners are listed left/top/right/bottom (CCW,
    // starting by going up the left edge), matching the reference file.
    {
        PointF corner = { r->bodyX - r->bodyHalfWidth, r->bodyY - r->bodyHalfHeight };
        float width = r->bodyHalfWidth * 2.0f;
        float height = r->bodyHalfHeight * 2.0f;

        PointF bl = { 0.0f, 0.0f };
        PointF tl = { 0.0f, height };
        PointF tr = { width, height };
        PointF br = { width, 0.0f };

        PointF jointInRob = { r->kneeCircle.x - corner.x, r->kneeCircle.y - corner.y };

        // rectangle's own centroid (uniform density assumed) -- exactly
        // its own center. (This function used to also translate the
        // leg's own centroid into this corner-relative frame here, to
        // blend it with rectCentroid into a combined body+leg system
        // mass center -- Rob.txt now writes rectCentroid alone, see the
        // comment below, so that leg-translation step is gone; the
        // on-screen mass-center dot still does that same blend itself,
        // see renderer.c's computeRockyMassCenterWorld.)
        PointF rectCentroid = { r->bodyHalfWidth, r->bodyHalfHeight };

        // Rob.txt now writes its OWN geometric centroid (rectCentroid)
        // rather than the combined body+leg system's center of mass --
        // Rob.txt describes the rectangle body alone, so its own
        // centroid should stay fixed regardless of the Body Wt/Leg Wt
        // ratio (the on-screen mass-center dot, computeRockyMassCenterWorld,
        // still IS the combined blend -- that's unchanged and still
        // draggable -- it just no longer has a slot of its own to be
        // written into either export file). rockyBw/rockyLw/
        // rockyTotalWeight (computed once at the top of this function)
        // are still used below, just for bodyMassShare's split of
        // actualWeight, not for this position anymore.

        // ROCKY_EXPORT_SCALE (config.h) applied here, right before writing
        // -- everything above this point stays in plain world units so the
        // combined-COM math above reads naturally; only the numbers
        // actually written to Rob.txt get scaled. Weight is left alone,
        // it's not a length.
        bl.x *= ROCKY_EXPORT_SCALE; bl.y *= ROCKY_EXPORT_SCALE;
        tl.x *= ROCKY_EXPORT_SCALE; tl.y *= ROCKY_EXPORT_SCALE;
        tr.x *= ROCKY_EXPORT_SCALE; tr.y *= ROCKY_EXPORT_SCALE;
        br.x *= ROCKY_EXPORT_SCALE; br.y *= ROCKY_EXPORT_SCALE;
        jointInRob.x *= ROCKY_EXPORT_SCALE; jointInRob.y *= ROCKY_EXPORT_SCALE;
        rectCentroid.x *= ROCKY_EXPORT_SCALE; rectCentroid.y *= ROCKY_EXPORT_SCALE;

        FILE* f = fopen("RockyExport\\Rob.txt", "w");
        if (!f)
            return 0;

        // First line format: "x y weight" -- massen mittelpunkt's x/y,
        // then this file's own SHARE of the real total mass (Rocky's own
        // actualWeight field, input.c's hActualWeightEdit). Rob.txt
        // describes the rectangle body, Arm.txt (below) describes the
        // leg -- each should carry only ITS OWN portion of actualWeight,
        // split by the same Body Wt/Leg Wt ratio that already positions
        // the mass-center dot (rockyBw/rockyTotalWeight, computed once at
        // the top of this function), not the full total in both places:
        // writing the whole actualWeight here AND a nonzero leg share in
        // Arm.txt would double-count the leg's mass for any consumer
        // that adds the two files' weights together. bodyMassShare +
        // Arm.txt's own legMassShare always sum back to exactly
        // actualWeight, whatever the ratio is set to.
        // Plain space-separated floats, no parentheses -- matches every
        // other line in this file (the joint line and the 4 edge lines
        // right below).
        float bodyMassShare = r->actualWeight * (rockyBw / rockyTotalWeight);
        fprintf(f, "%.6f %.6f %.6f\n", rectCentroid.x, rectCentroid.y, bodyMassShare);
        fprintf(f, "%.6f %.6f\n", jointInRob.x, jointInRob.y);

        // left, top, right, bottom -- each one's end matches the next
        // one's start, same chained convention as Arm.txt below
        RobArmSegment robEdges[4] = {
            { bl, tl, { (bl.x + tl.x) * 0.5f, (bl.y + tl.y) * 0.5f } },
            { tl, tr, { (tl.x + tr.x) * 0.5f, (tl.y + tr.y) * 0.5f } },
            { tr, br, { (tr.x + br.x) * 0.5f, (tr.y + br.y) * 0.5f } },
            { br, bl, { (br.x + bl.x) * 0.5f, (br.y + bl.y) * 0.5f } },
        };

        for (int i = 0; i < 4; i++)
        {
            // degenerate "center" for a straight edge -- see this
            // section's top comment
            fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n",
                robEdges[i].start.x, robEdges[i].start.y,
                robEdges[i].end.x, robEdges[i].end.y,
                robEdges[i].center.x, robEdges[i].center.y);
        }

        fclose(f);
    }

    // ---- Arm.txt: knee circle + shin arc 1 + shin arc 2 + foot circle ----
    //
    // 6 lines total, all genuine 3-point arcs -- start, end, and a THIRD
    // POINT THAT ACTUALLY LIES ON THE ARC's curve between them -- the same
    // convention this app's own drawArc calls already use elsewhere
    // (renderer.c), rather than the (start, end, CENTER) triples this file
    // used everywhere else (Rob.txt's edges, and this same Arm.txt block's
    // own 4/6-segment versions before this one):
    //   1-2: knee circle, split into its 2 halves at shin2KneeTangent/
    //        shin1KneeTangent (same points the connectors tangent it at)
    //   3:   shin arc 1 (the convex connector, knee -> foot)
    //   4:   shin arc 2 (the concave connector, knee -> foot)
    //   5-6: foot circle, split the same way as the knee, at
    //        shin1FootTangent/shin2FootTangent
    {
        // ---- knee circle, halved ----
        // shinArc1Angle/shinArc2Angle are the exact angles circleEdge
        // already placed shin1KneeTangent/shin2KneeTangent at, so the two
        // halves' own arc-midpoints fall right out of them: sweeping from
        // kneeAngle1 to kneeAngle2 the increasing-angle way covers "da"
        // degrees, continuing the same direction the rest of the way
        // around covers the complementary (360-da) -- together the two
        // exactly complete the circle.
        float kneeAngle1 = r->shinArc2Angle;
        float kneeAngle2 = r->shinArc1Angle;
        float kneeDa = robArmWrap360(kneeAngle2 - kneeAngle1);
        PointF kneeMidHalf1 = circleEdge(r->kneeCircle, r->kneeRadius, kneeAngle1 + kneeDa * 0.5f);
        PointF kneeMidHalf2 = circleEdge(r->kneeCircle, r->kneeRadius, kneeAngle1 + (kneeDa - 360.0f) * 0.5f);

        // ---- foot circle, halved the same way ----
        // shin1FootTangent/shin2FootTangent weren't placed via a stored
        // angle parameter the way the knee's own tangent points were (they
        // came out of internalTangentPoint/circleTowardPoint instead), so
        // their angles around footCircle have to be measured directly.
        float footAngle1 = robArmAngleAroundDeg(r->footCircle, shin1FootTangent);
        float footAngle2 = robArmAngleAroundDeg(r->footCircle, shin2FootTangent);
        float footDa = robArmWrap360(footAngle2 - footAngle1);
        PointF footMidHalf1 = circleEdge(r->footCircle, r->footRadius, footAngle1 + footDa * 0.5f);
        PointF footMidHalf2 = circleEdge(r->footCircle, r->footRadius, footAngle1 + (footDa - 360.0f) * 0.5f);

        // joint-relative + ROCKY_EXPORT_SCALE (config.h), same convention
        // as everything else this function writes -- has to match Rob.txt's
        // own scale since the joint is the literal same physical point in
        // both files.
#define ARM_PT(p) { ((p).x - joint.x) * ROCKY_EXPORT_SCALE, ((p).y - joint.y) * ROCKY_EXPORT_SCALE }
        PointF kneeP1 = ARM_PT(shin2KneeTangent);
        PointF kneeP2 = ARM_PT(shin1KneeTangent);
        PointF kneeM1 = ARM_PT(kneeMidHalf1);
        PointF kneeM2 = ARM_PT(kneeMidHalf2);

        PointF shin1Start = ARM_PT(shin1KneeTangent);
        PointF shin1End   = ARM_PT(shin1FootTangent);
        PointF shin1Mid_  = ARM_PT(shin1Mid);

        PointF shin2Start = ARM_PT(shin2KneeTangent);
        PointF shin2End   = ARM_PT(shin2FootTangent);
        PointF shin2Mid_  = ARM_PT(shin2Mid);

        PointF footP1 = ARM_PT(shin1FootTangent);
        PointF footP2 = ARM_PT(shin2FootTangent);
        PointF footM1 = ARM_PT(footMidHalf1);
        PointF footM2 = ARM_PT(footMidHalf2);
#undef ARM_PT

        // legCentroidRelJoint was already computed above (needed earlier,
        // for Rob.txt's own combined-system mass center) from the FULL
        // leg's true outline (knee + foot + both connectors) -- still the
        // whole leg's center of mass, same meaning as before.
        FILE* f = fopen("RockyExport\\Arm.txt", "w");
        if (!f)
            return 0;

        // Third number here used to be r->legWeight directly -- but
        // that field is only ever a RATIO knob against bodyWeight (see
        // this function's own rockyBw/rockyLw comment; Body Wt=2/Leg
        // Wt=1 means the exact same thing as 200/100), never a real
        // mass, so Arm.txt was exporting a meaningless number as if it
        // were the leg's actual weight. Now uses the leg's real SHARE of
        // the one real total mass (actualWeight, input.c's
        // hActualWeightEdit -- the same number Rob.txt's own weight
        // field is) -- i.e. actualWeight split by the same Body Wt/Leg
        // Wt ratio that already positions the mass-center dot, so typing
        // a bigger Leg Wt to nudge that dot now also, correctly, shifts
        // more of the real total mass onto the leg here.
        float legMassShare = r->actualWeight * (rockyLw / rockyTotalWeight);

        fprintf(f, "%.6f %.6f %.6f\n",
            legCentroidRelJoint.x * ROCKY_EXPORT_SCALE,
            legCentroidRelJoint.y * ROCKY_EXPORT_SCALE,
            legMassShare);
        fprintf(f, "%.6f %.6f\n", 0.0f, 0.0f);

        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", kneeP1.x, kneeP1.y, kneeP2.x, kneeP2.y, kneeM1.x, kneeM1.y);
        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", kneeP1.x, kneeP1.y, kneeP2.x, kneeP2.y, kneeM2.x, kneeM2.y);
        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", shin1Start.x, shin1Start.y, shin1End.x, shin1End.y, shin1Mid_.x, shin1Mid_.y);
        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", shin2Start.x, shin2Start.y, shin2End.x, shin2End.y, shin2Mid_.x, shin2Mid_.y);
        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", footP1.x, footP1.y, footP2.x, footP2.y, footM1.x, footM1.y);
        fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", footP1.x, footP1.y, footP2.x, footP2.y, footM2.x, footM2.y);

        fclose(f);
    }

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved Rocky body/leg as Rob.txt + Arm.txt in: %s\\RockyExport\n", path);

    return 1;
}

// ---- Rob.txt / Leg.txt export (Semni + Stilo) ----
//
// Same overall convention as saveRockyAsRobArm above (mass+weight line,
// joint line(s), then a list of (start, end, mid-ON-the-curve) arc
// triples), generalized to Semni's/Stilo's arc-based torso (head circle,
// butt circle, 2 connecting seam arcs -- topologically the same shape as
// Rocky's own knee/foot leg, just under different field names) and to
// Semni's two-stage hip->knee->foot leg / Stilo's two independent
// single-stage hip->feet legs.
//
// Semni and Stilo now have their own bodyWeight/legWeight/actualWeight
// fields too (same idea as Rocky's own, see app.h's Semni/Stilo comments)
// -- every mass line below is actualWeight split by the bodyWeight/
// legWeight ratio (Stilo's legWeight covers both legs combined, split
// evenly between Leg1.txt/Leg2.txt), same "real, ratio-derived, no
// double-counting" design as Rocky's own Rob.txt/Arm.txt. Each piece's
// own x/y position is still that piece's plain geometric centroid, NOT a
// mass-weighted combination across pieces -- same deliberate choice
// Rocky's own Rob.txt makes (see saveRockyAsRobArm's own comment): the
// combined-system center of mass is what the ON-SCREEN draggable dot
// shows (renderer.c's computeSemniMassCenterWorld/
// computeStiloMassCenterWorld), not what gets written to either file.
//
// ROBOT_LEG_EXPORT_SCALE reuses ROCKY_EXPORT_SCALE (config.h) -- there's
// no independent calibration for Semni/Stilo's own export, so this is a
// reasonable placeholder rather than a verified value.
#define ROBOT_LEG_EXPORT_SCALE ROCKY_EXPORT_SCALE

// ChainTangents itself (the scratch result type for the two
// tangent-computing helpers just below) now lives in save.h -- moved
// there, along with these two functions and sampleLimbStageOutline just
// further down, so renderer.c's Semni/Stilo mass-center markers can reuse
// them (see save.h's own comment on each).

// Torso seam-arc style: BOTH connecting arcs are convex (filletFromAttachAngle)
// and BOTH use internalTangentPoint for their far tangent -- matches
// drawSemniBody's/drawStiloBody's own seamArc1/seamArc2 construction
// exactly (unlike the thigh/shin-style pairing below, where the second
// arc bulges the other way).
ChainTangents computeSeamStyleTangents(PointF c1, float r1, PointF c2, float r2,
                                               float arc1AngleDeg, float arc2AngleDeg,
                                               float minR, float maxR)
{
    ChainTangents t;
    PointF axisMid = { (c1.x + c2.x) * 0.5f, (c1.y + c2.y) * 0.5f };

    t.fillet1 = filletFromAttachAngle(c1, r1, c2, r2, arc1AngleDeg, minR, maxR);
    t.c1Tan1 = circleEdge(c1, r1, arc1AngleDeg);
    t.c2Tan1 = internalTangentPoint(t.fillet1.center, t.fillet1.radius, c2, r2);
    t.mid1 = circleTowardPoint(t.fillet1.center, t.fillet1.radius, axisMid);

    t.fillet2 = filletFromAttachAngle(c1, r1, c2, r2, arc2AngleDeg, minR, maxR);
    t.c1Tan2 = circleEdge(c1, r1, arc2AngleDeg);
    t.c2Tan2 = internalTangentPoint(t.fillet2.center, t.fillet2.radius, c2, r2);
    t.mid2 = circleTowardPoint(t.fillet2.center, t.fillet2.radius, axisMid);

    return t;
}

// Limb (thigh/shin) style: arc1 convex + internalTangentPoint (same as
// above), but arc2 is CONCAVE (filletFromAttachAngleConcave) + its far
// tangent found via circleTowardPoint(fillet2, c2) instead -- matches
// drawThigh/drawShin/drawRockyLeg/drawStiloThigh1's own construction
// (same pattern saveRockyAsRobArm's shin1/shin2 already uses above).
ChainTangents computeLimbStyleTangents(PointF c1, float r1, PointF c2, float r2,
                                               float arc1AngleDeg, float arc2AngleDeg,
                                               float minR, float maxR1, float maxR2)
{
    ChainTangents t;
    PointF axisMid = { (c1.x + c2.x) * 0.5f, (c1.y + c2.y) * 0.5f };

    t.fillet1 = filletFromAttachAngle(c1, r1, c2, r2, arc1AngleDeg, minR, maxR1);
    t.c1Tan1 = circleEdge(c1, r1, arc1AngleDeg);
    t.c2Tan1 = internalTangentPoint(t.fillet1.center, t.fillet1.radius, c2, r2);
    t.mid1 = circleTowardPoint(t.fillet1.center, t.fillet1.radius, axisMid);

    t.fillet2 = filletFromAttachAngleConcave(c1, r1, c2, r2, arc2AngleDeg, minR, maxR2);
    t.c1Tan2 = circleEdge(c1, r1, arc2AngleDeg);
    t.c2Tan2 = circleTowardPoint(t.fillet2.center, t.fillet2.radius, c2);
    t.mid2 = circleTowardPoint(t.fillet2.center, t.fillet2.radius, axisMid);

    return t;
}

// Writes one (start, end, mid) arc/segment line, translated by -origin and
// scaled by "scale". Every shape line in Semni's/Stilo's Rob.txt/Leg.txt/
// Leg1.txt/Leg2.txt now leads with a type flag -- "0" here -- followed by
// the same 6 floats this always wrote, so a reader can tell an arc line
// (this one) apart from a full-circle line (writeFullCircleLine below)
// before parsing the rest. Rocky's own Rob.txt/Arm.txt (saveRockyAsRobArm
// above) are UNCHANGED and still have no leading flag -- this flagged
// format is specific to the newer Semni/Stilo export.
static void writeArcLine(FILE* f, PointF start, PointF end, PointF mid, PointF origin, float scale)
{
    fprintf(f, "0 %.6f %.6f %.6f %.6f %.6f %.6f\n",
        (start.x - origin.x) * scale, (start.y - origin.y) * scale,
        (end.x - origin.x) * scale, (end.y - origin.y) * scale,
        (mid.x - origin.x) * scale, (mid.y - origin.y) * scale);
}

// Writes one FULL circle as a single line: type flag "1", followed by its
// center and radius -- 4 tokens total, shorter than writeArcLine's 7
// (flag + 6 floats) since a circle only needs 3 numbers to describe fully,
// with no padding fields to reach a common width. A reader tells the two
// line kinds apart from the leading flag alone, so there's no need for
// every line to be the same length. Every one of Semni's/Stilo's body
// circles (head, butt, hip(s), knee, foot/feet) is a genuine, complete
// circle -- the neighboring seam/thigh/shin arcs just happen to connect to
// points on its boundary -- so unlike those connecting arcs, it never
// needs the tangent-point splitting an earlier version of this file used
// (2 halves for most circles, 4 pieces for Semni's kneeCircle):
// center+radius fully and exactly describes the circle in one line, with
// nothing lost.
static void writeFullCircleLine(FILE* f, PointF center, float radius, PointF origin, float scale)
{
    fprintf(f, "1 %.6f %.6f %.6f\n",
        (center.x - origin.x) * scale, (center.y - origin.y) * scale,
        radius * scale);
}

// Fine polygon approximation of a two-circle-plus-two-fillets stage's
// outline (torso seam stage, a Semni thigh/shin stage, or a Stilo leg
// stage) -- same 4-piece traversal saveRockyAsRobArm's own leg centroid
// uses (connector1, c2's own boundary arc, connector2, c1's own boundary
// arc), reused here for the centroid of any such stage. Purely for the
// approximate centroid below -- doesn't affect the exact arc endpoints
// written to file. "steps" is the per-arc sample count (each of the 4
// pieces gets "steps+1" points, so "out" must have room for
// 4*(steps+1)) -- CALLER-SUPPLIED, not hardcoded, specifically so
// renderer.c's own mass-center markers can pass a coarser count
// (ROCKY_MASS_CENTER_ARC_SAMPLES) against their own smaller stack
// buffers than save.c's own ROB_ARM_ARC_SAMPLES-sized ones use. This
// used to hardcode ROB_ARM_ARC_SAMPLES internally regardless of what the
// caller's buffer was actually sized for, which silently overflowed
// renderer.c's smaller buffers by nearly 3x (crashing as soon as Semni's
// mass-center dot was computed) the moment this got reused outside
// save.c -- steps is now REQUIRED to match the buffer "out" actually
// points at.
int sampleLimbStageOutline(PointF c1, float r1, PointF c2, float r2, ChainTangents t, int steps, PointF* out)
{
    int n = 0;
    n += robArmSampleArcThroughMid(t.fillet1.center, t.c1Tan1, t.mid1, t.c2Tan1, steps, out + n);
    n += robArmSampleArcAwayFrom(c2, t.c2Tan1, t.c2Tan2, c1, steps, out + n);
    n += robArmSampleArcThroughMid(t.fillet2.center, t.c2Tan2, t.mid2, t.c1Tan2, steps, out + n);
    n += robArmSampleArcAwayFrom(c1, t.c1Tan2, t.c1Tan1, c2, steps, out + n);
    return n;
}

int saveSemniAsRobLeg(AppState* app)
{
    Semni* s = &app->robotScene.robot;

    CreateDirectoryA("SemniExport", NULL);

    // Real, ratio-derived mass shares -- same "bodyWeight/legWeight are
    // ONLY ever meaningful as a ratio against each other, actualWeight is
    // the one real total mass, split by that ratio with no double-
    // counting" design as Rocky's own saveRockyAsRobArm (see that
    // function's own bodyMassShare/legMassShare). Floors the ratio at an
    // even 50/50 if both weights are ~0, same guard Rocky's version uses.
    float semniBw = s->bodyWeight;
    float semniLw = s->legWeight;
    float semniTotalWeight = semniBw + semniLw;
    if (semniTotalWeight <= 1e-6f)
    {
        semniBw = 0.5f;
        semniLw = 0.5f;
        semniTotalWeight = 1.0f;
    }
    float semniBodyMassShare = s->actualWeight * (semniBw / semniTotalWeight);
    float semniLegMassShare = s->actualWeight * (semniLw / semniTotalWeight);

    // ---- Rob.txt: arc-based torso (head circle, butt circle, 2 seam arcs) ----
    //
    // Local origin is the head circle's own center -- Semni's physical
    // headX-based circle (see renderer.c's own comment on the head/butt
    // display-name swap; this uses the physical field, not whichever
    // label the UI happens to show for it). Joint line gives the hip
    // (innerCircle) position relative to that origin, same "joint
    // location relative to this file's own origin" convention Rocky's
    // Rob.txt uses for its own knee joint.
    {
        PointF headC = { s->headX, s->y };
        PointF buttC = { s->buttX, s->y };

        ChainTangents seam = computeSeamStyleTangents(headC, s->headRadius, buttC, s->buttRadius,
                                                        s->seamArc1Angle, s->seamArc2Angle,
                                                        MIN_ARC_R, MAX_ARC_R);

        PointF poly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
        int polyN = sampleLimbStageOutline(headC, s->headRadius, buttC, s->buttRadius, seam, ROB_ARM_ARC_SAMPLES, poly);
        PointF centroidWorld = robArmPolygonCentroid(poly, polyN);
        PointF centroid = { (centroidWorld.x - headC.x) * ROBOT_LEG_EXPORT_SCALE, (centroidWorld.y - headC.y) * ROBOT_LEG_EXPORT_SCALE };

        PointF jointRel = { (s->innerCircle.x - headC.x) * ROBOT_LEG_EXPORT_SCALE, (s->innerCircle.y - headC.y) * ROBOT_LEG_EXPORT_SCALE };

        FILE* f = fopen("SemniExport\\Rob.txt", "w");
        if (!f)
            return 0;

        fprintf(f, "%.6f %.6f %.6f\n", centroid.x, centroid.y, semniBodyMassShare);
        fprintf(f, "%.6f %.6f\n", jointRel.x, jointRel.y);

        writeFullCircleLine(f, headC, s->headRadius, headC, ROBOT_LEG_EXPORT_SCALE);

        writeArcLine(f, seam.c1Tan1, seam.c2Tan1, seam.mid1, headC, ROBOT_LEG_EXPORT_SCALE);
        writeArcLine(f, seam.c2Tan2, seam.c1Tan2, seam.mid2, headC, ROBOT_LEG_EXPORT_SCALE);

        writeFullCircleLine(f, buttC, s->buttRadius, headC, ROBOT_LEG_EXPORT_SCALE);

        fclose(f);
    }

    // ---- Leg.txt: two-stage hip -> knee -> foot leg ----
    //
    // Local origin is the hip (innerCircle) -- same "origin AT the joint,
    // so its own joint line is trivially 0 0" convention Rocky's Arm.txt
    // uses.
    {
        PointF hipC = s->innerCircle;
        PointF kneeC = s->kneeCircle;
        PointF footC = s->footCircle;

        ChainTangents thigh = computeLimbStyleTangents(hipC, s->innerRadius, kneeC, s->kneeRadius,
                                                          s->thighArc1Angle, s->thighArc2Angle,
                                                          MIN_THIGH_ARC_R, MAX_SEMNI_THIGH_ARC_R, MAX_THIGH_ARC2_CONCAVE_R);
        ChainTangents shin = computeLimbStyleTangents(kneeC, s->kneeRadius, footC, s->footRadius,
                                                         s->shinArc1Angle, s->shinArc2Angle,
                                                         MIN_SHIN_ARC_R, MAX_SHIN_ARC_R, MAX_SHIN_ARC2_CONCAVE_R);

        // Approximate leg centroid: the plain average of the thigh stage's
        // and shin stage's own centroids -- a simplification (an exact
        // combined centroid would need each stage's own area as a
        // weight), consistent with this whole export already hardcoding
        // weight=1.0 rather than modeling real per-part mass.
        PointF thighPoly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
        int thighN = sampleLimbStageOutline(hipC, s->innerRadius, kneeC, s->kneeRadius, thigh, ROB_ARM_ARC_SAMPLES, thighPoly);
        PointF thighCentroid = robArmPolygonCentroid(thighPoly, thighN);

        PointF shinPoly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
        int shinN = sampleLimbStageOutline(kneeC, s->kneeRadius, footC, s->footRadius, shin, ROB_ARM_ARC_SAMPLES, shinPoly);
        PointF shinCentroid = robArmPolygonCentroid(shinPoly, shinN);

        PointF legCentroidWorld = { (thighCentroid.x + shinCentroid.x) * 0.5f, (thighCentroid.y + shinCentroid.y) * 0.5f };
        PointF legCentroid = { (legCentroidWorld.x - hipC.x) * ROBOT_LEG_EXPORT_SCALE, (legCentroidWorld.y - hipC.y) * ROBOT_LEG_EXPORT_SCALE };

        FILE* f = fopen("SemniExport\\Leg.txt", "w");
        if (!f)
            return 0;

        fprintf(f, "%.6f %.6f %.6f\n", legCentroid.x, legCentroid.y, semniLegMassShare);
        fprintf(f, "%.6f %.6f\n", 0.0f, 0.0f);

        writeFullCircleLine(f, hipC, s->innerRadius, hipC, ROBOT_LEG_EXPORT_SCALE);

        writeArcLine(f, thigh.c1Tan1, thigh.c2Tan1, thigh.mid1, hipC, ROBOT_LEG_EXPORT_SCALE);
        writeArcLine(f, thigh.c1Tan2, thigh.c2Tan2, thigh.mid2, hipC, ROBOT_LEG_EXPORT_SCALE);

        writeFullCircleLine(f, kneeC, s->kneeRadius, hipC, ROBOT_LEG_EXPORT_SCALE);

        writeArcLine(f, shin.c1Tan1, shin.c2Tan1, shin.mid1, hipC, ROBOT_LEG_EXPORT_SCALE);
        writeArcLine(f, shin.c1Tan2, shin.c2Tan2, shin.mid2, hipC, ROBOT_LEG_EXPORT_SCALE);

        writeFullCircleLine(f, footC, s->footRadius, hipC, ROBOT_LEG_EXPORT_SCALE);

        fclose(f);
    }

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved Semni body/leg as Rob.txt + Leg.txt in: %s\\SemniExport\n", path);

    return 1;
}

// Writes one Stilo leg (hip->feet, single stage) as an 8-line file --
// structurally identical to Rocky's own Arm.txt (mass+weight, joint "0 0",
// hip circle split into 2 halves, thigh arc 1, thigh arc 2, feet circle
// split into 2 halves), just under Stilo's own hipCircle/feetCircle/
// thighArc1Angle/thighArc2Angle field names. Shared by both of Stilo's
// legs -- caller passes leg 1's or leg 2's own fields/filename, plus that
// leg's own share of the combined leg mass (massShare) -- see
// saveStiloAsRobLeg's own comment on how that combined leg share gets
// split evenly between the two physical legs.
static int writeStiloLegFile(const char* filename, PointF hipC, float hipR, PointF feetC, float feetR,
                              float thighArc1AngleDeg, float thighArc2AngleDeg, float massShare)
{
    ChainTangents thigh = computeLimbStyleTangents(hipC, hipR, feetC, feetR,
                                                     thighArc1AngleDeg, thighArc2AngleDeg,
                                                     MIN_THIGH_ARC_R, MAX_SEMNI_THIGH_ARC_R, MAX_THIGH_ARC2_CONCAVE_R);

    PointF poly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
    int polyN = sampleLimbStageOutline(hipC, hipR, feetC, feetR, thigh, ROB_ARM_ARC_SAMPLES, poly);
    PointF centroidWorld = robArmPolygonCentroid(poly, polyN);
    PointF centroid = { (centroidWorld.x - hipC.x) * ROBOT_LEG_EXPORT_SCALE, (centroidWorld.y - hipC.y) * ROBOT_LEG_EXPORT_SCALE };

    FILE* f = fopen(filename, "w");
    if (!f)
        return 0;

    fprintf(f, "%.6f %.6f %.6f\n", centroid.x, centroid.y, massShare);
    fprintf(f, "%.6f %.6f\n", 0.0f, 0.0f);

    writeFullCircleLine(f, hipC, hipR, hipC, ROBOT_LEG_EXPORT_SCALE);

    writeArcLine(f, thigh.c1Tan1, thigh.c2Tan1, thigh.mid1, hipC, ROBOT_LEG_EXPORT_SCALE);
    writeArcLine(f, thigh.c1Tan2, thigh.c2Tan2, thigh.mid2, hipC, ROBOT_LEG_EXPORT_SCALE);

    writeFullCircleLine(f, feetC, feetR, hipC, ROBOT_LEG_EXPORT_SCALE);

    fclose(f);
    return 1;
}

int saveStiloAsRobLeg(AppState* app)
{
    Stilo* s = &app->robotScene.stilo;

    CreateDirectoryA("StiloExport", NULL);

    // Real, ratio-derived mass shares -- same design as Semni's own
    // saveSemniAsRobLeg (see that function's own comment). Stilo's
    // legWeight is the one COMBINED value for both legs together (see
    // app.h's own comment on Stilo's legWeight), so the leg's own share of
    // actualWeight is split evenly (50/50) between Leg1.txt and Leg2.txt --
    // there's no per-leg weight to split it by any other ratio.
    float stiloBw = s->bodyWeight;
    float stiloLw = s->legWeight;
    float stiloTotalWeight = stiloBw + stiloLw;
    if (stiloTotalWeight <= 1e-6f)
    {
        stiloBw = 0.5f;
        stiloLw = 0.5f;
        stiloTotalWeight = 1.0f;
    }
    float stiloBodyMassShare = s->actualWeight * (stiloBw / stiloTotalWeight);
    float stiloLegMassShare = s->actualWeight * (stiloLw / stiloTotalWeight);
    float stiloPerLegMassShare = stiloLegMassShare * 0.5f;

    // ---- Rob.txt: same arc-based torso shape as Semni's own, plus TWO
    // joint lines (one per leg) instead of Semni's one ----
    {
        PointF headC = { s->headX, s->y };
        PointF buttC = { s->buttX, s->y };

        ChainTangents seam = computeSeamStyleTangents(headC, s->headRadius, buttC, s->buttRadius,
                                                        s->seamArc1Angle, s->seamArc2Angle,
                                                        MIN_ARC_R, MAX_ARC_R);

        PointF poly[4 * (ROB_ARM_ARC_SAMPLES + 1)];
        int polyN = sampleLimbStageOutline(headC, s->headRadius, buttC, s->buttRadius, seam, ROB_ARM_ARC_SAMPLES, poly);
        PointF centroidWorld = robArmPolygonCentroid(poly, polyN);
        PointF centroid = { (centroidWorld.x - headC.x) * ROBOT_LEG_EXPORT_SCALE, (centroidWorld.y - headC.y) * ROBOT_LEG_EXPORT_SCALE };

        PointF joint1Rel = { (s->hip1Circle.x - headC.x) * ROBOT_LEG_EXPORT_SCALE, (s->hip1Circle.y - headC.y) * ROBOT_LEG_EXPORT_SCALE };
        PointF joint2Rel = { (s->hip2Circle.x - headC.x) * ROBOT_LEG_EXPORT_SCALE, (s->hip2Circle.y - headC.y) * ROBOT_LEG_EXPORT_SCALE };

        FILE* f = fopen("StiloExport\\Rob.txt", "w");
        if (!f)
            return 0;

        fprintf(f, "%.6f %.6f %.6f\n", centroid.x, centroid.y, stiloBodyMassShare);
        fprintf(f, "%.6f %.6f\n", joint1Rel.x, joint1Rel.y);
        fprintf(f, "%.6f %.6f\n", joint2Rel.x, joint2Rel.y);

        writeFullCircleLine(f, headC, s->headRadius, headC, ROBOT_LEG_EXPORT_SCALE);

        writeArcLine(f, seam.c1Tan1, seam.c2Tan1, seam.mid1, headC, ROBOT_LEG_EXPORT_SCALE);
        writeArcLine(f, seam.c2Tan2, seam.c1Tan2, seam.mid2, headC, ROBOT_LEG_EXPORT_SCALE);

        writeFullCircleLine(f, buttC, s->buttRadius, headC, ROBOT_LEG_EXPORT_SCALE);

        fclose(f);
    }

    // ---- Leg1.txt / Leg2.txt: each leg's own single-stage hip -> feet ----
    if (!writeStiloLegFile("StiloExport\\Leg1.txt", s->hip1Circle, s->hip1Radius, s->feet1Circle, s->feet1Radius,
                            s->thigh1Arc1Angle, s->thigh1Arc2Angle, stiloPerLegMassShare))
        return 0;

    if (!writeStiloLegFile("StiloExport\\Leg2.txt", s->hip2Circle, s->hip2Radius, s->feet2Circle, s->feet2Radius,
                            s->thigh2Arc1Angle, s->thigh2Arc2Angle, stiloPerLegMassShare))
        return 0;

    char path[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, path);
    printf("Saved Stilo body/legs as Rob.txt + Leg1.txt + Leg2.txt in: %s\\StiloExport\n", path);

    return 1;
}

// ---- Test start (see save.h) ----

typedef struct { const char* key; size_t offset; } PoseField;

#define SF(m) { #m, offsetof(Semni, m) }
static const PoseField kSemniFields[] = {
    SF(headX), SF(buttX), SF(y), SF(headRadius), SF(buttRadius), SF(seamArc1Angle), SF(seamArc2Angle),
    SF(innerCircle.x), SF(innerCircle.y), SF(innerRadius), SF(kneeCircle.x), SF(kneeCircle.y), SF(kneeRadius),
    SF(thighArc1Angle), SF(thighArc2Angle), SF(footCircle.x), SF(footCircle.y), SF(footRadius),
    SF(shinArc1Angle), SF(shinArc2Angle), SF(angle), SF(hipAngle), SF(kneeAngle),
    SF(bodyWeight), SF(legWeight), SF(actualWeight),
};
#define RF(m) { #m, offsetof(Rocky, m) }
static const PoseField kRockyFields[] = {
    RF(bodyX), RF(bodyY), RF(bodyHalfWidth), RF(bodyHalfHeight), RF(kneeCircle.x), RF(kneeCircle.y), RF(kneeRadius),
    RF(footCircle.x), RF(footCircle.y), RF(footRadius), RF(shinArc1Angle), RF(shinArc2Angle),
    RF(angle), RF(kneeAngle), RF(bodyWeight), RF(legWeight), RF(actualWeight),
};
#define TF(m) { #m, offsetof(Stilo, m) }
static const PoseField kStiloFields[] = {
    TF(headX), TF(buttX), TF(y), TF(headRadius), TF(buttRadius), TF(seamArc1Angle), TF(seamArc2Angle), TF(angle),
    TF(hip1Circle.x), TF(hip1Circle.y), TF(hip1Radius), TF(hip1Angle), TF(feet1Circle.x), TF(feet1Circle.y), TF(feet1Radius),
    TF(thigh1Arc1Angle), TF(thigh1Arc2Angle),
    TF(hip2Circle.x), TF(hip2Circle.y), TF(hip2Radius), TF(hip2Angle), TF(feet2Circle.x), TF(feet2Circle.y), TF(feet2Radius),
    TF(thigh2Arc1Angle), TF(thigh2Arc2Angle), TF(bodyWeight), TF(legWeight), TF(actualWeight),
};

// The active kind's struct inside "scene", and its field table.
static char* poseFieldTable(RobotScene* scene, RobotKind kind, const PoseField** table, int* count)
{
    switch (kind)
    {
        case ROBOT_KIND_ROCKY:
            *table = kRockyFields; *count = sizeof(kRockyFields) / sizeof(kRockyFields[0]);
            return (char*)&scene->rocky;
        case ROBOT_KIND_STILO:
            *table = kStiloFields; *count = sizeof(kStiloFields) / sizeof(kStiloFields[0]);
            return (char*)&scene->stilo;
        case ROBOT_KIND_SEMNI:
        default:
            *table = kSemniFields; *count = sizeof(kSemniFields) / sizeof(kSemniFields[0]);
            return (char*)&scene->robot;
    }
}

static int allocTestStartStrokes(TestStart* t, int strokes, int pointFloats)
{
    t->strokeCount = strokes;
    t->pointCount  = pointFloats;
    t->strokeStart = (int*)malloc(sizeof(int) * (size_t)(strokes + 1));
    t->strokeWidth = (float*)malloc(sizeof(float) * (size_t)(strokes + 1));
    t->strokeCol   = (COLORREF*)malloc(sizeof(COLORREF) * (size_t)(strokes + 1));
    t->strokeLay   = (int*)malloc(sizeof(int) * (size_t)(strokes + 1));
    t->pts         = (float*)malloc(sizeof(float) * (size_t)(pointFloats + 2));
    if (t->strokeStart && t->strokeWidth && t->strokeCol && t->strokeLay && t->pts)
        return 1;
    freeTestStart(t);
    return 0;
}

void freeTestStart(TestStart* t)
{
    free(t->strokeStart); free(t->strokeWidth); free(t->strokeCol); free(t->strokeLay); free(t->pts);
    t->strokeStart = NULL; t->strokeWidth = NULL; t->strokeCol = NULL; t->strokeLay = NULL; t->pts = NULL;
    t->strokeCount = 0;
    t->pointCount = 0;
}

int copyEnvironmentToTestStart(TestStart* t)
{
    if (!allocTestStartStrokes(t, canvas.strokeCount, canvas.pointCount))
        return 0;
    for (int s = 0; s < canvas.strokeCount; s++)
    {
        t->strokeStart[s] = strokeStarts[s];
        t->strokeWidth[s] = strokeThickness[s];
        t->strokeCol[s]   = strokeColor[s];
        t->strokeLay[s]   = (int)strokeLayer[s];
    }
    memcpy(t->pts, points, sizeof(float) * (size_t)canvas.pointCount);
    return 1;
}

int saveTestStart(const char* filename, const TestStart* t)
{
    FILE* f = fopen(filename, "w");
    if (!f) return 0;

    TestStart* src = (TestStart*)t;   // poseFieldTable hands out a non-const pointer; only read here
    const PoseField* table;
    int count;
    const char* base = poseFieldTable(&src->scene, t->kind, &table, &count);

    fprintf(f, "ROBOBUILDER_TEST_START=1\n");
    fprintf(f, "robot=%d\n", (int)t->kind);   // 0 Semni, 1 Rocky, 2 Stilo
    fprintf(f, "robotScale=%.9g\n", t->robotScale);
    fprintf(f, "arcLineBias=%.9g\n", t->arcLineBias);
    fprintf(f, "spurPruning=%d\n", t->spurPruning ? 1 : 0);
    fprintf(f, "slowMotion=%d\n", t->slowMotion ? 1 : 0);
    fprintf(f, "window=%d %d\n", t->windowWidth, t->windowHeight);
    if (t->kind == ROBOT_KIND_ROCKY)
    {
        fprintf(f, "legHidden=%d\n", t->scene.rocky.legHidden ? 1 : 0);
        fprintf(f, "bodyHidden=%d\n", t->scene.rocky.bodyHidden ? 1 : 0);
    }
    for (int i = 0; i < count; i++)
        fprintf(f, "%s=%.9g\n", table[i].key, *(const float*)(base + table[i].offset));

    // Environment: raw strokes, then their points (x y per line)
    fprintf(f, "strokes=%d\n", t->strokeCount);
    for (int s = 0; s < t->strokeCount; s++)
        fprintf(f, "%d %.9g %lu %d\n", t->strokeStart[s], t->strokeWidth[s],
                (unsigned long)t->strokeCol[s], t->strokeLay[s]);
    fprintf(f, "points=%d\n", t->pointCount);
    for (int i = 0; i + 1 < t->pointCount; i += 2)
        fprintf(f, "%.9g %.9g\n", t->pts[i], t->pts[i + 1]);
    fprintf(f, "END\n");

    int ok = !ferror(f);
    if (fclose(f) != 0) ok = 0;
    return ok;
}

int loadTestStart(const char* filename, TestStart* t)
{
    t->strokeStart = NULL; t->strokeWidth = NULL; t->strokeCol = NULL; t->strokeLay = NULL; t->pts = NULL;
    t->strokeCount = 0;
    t->pointCount = 0;
    t->robotScale = 1.0f;
    t->arcLineBias = 0.5f;
    t->spurPruning = TRUE;
    t->slowMotion = TRUE;
    t->windowWidth = 0;
    t->windowHeight = 0;

    FILE* f = fopen(filename, "r");
    if (!f) return 0;

    char line[160], key[64], text[96];
    int version = 0, kind = -1, strokes = -1;

    if (!fgets(line, sizeof(line), f) || sscanf(line, "ROBOBUILDER_TEST_START=%d", &version) != 1 || version != 1
        || !fgets(line, sizeof(line), f) || sscanf(line, "robot=%d", &kind) != 1
        || kind < 0 || kind >= ROBOT_KIND_COUNT)
    {
        fclose(f);
        return 0;
    }
    t->kind = (RobotKind)kind;

    const PoseField* table;
    int count;
    char* base = poseFieldTable(&t->scene, t->kind, &table, &count);

    while (strokes < 0 && fgets(line, sizeof(line), f))
    {
        if (sscanf(line, "%63[^=]=%95[^\n]", key, text) != 2) continue;
        float value = (float)strtod(text, NULL);

        if      (strcmp(key, "strokes") == 0)     strokes = atoi(text);
        else if (strcmp(key, "robotScale") == 0)  t->robotScale = value;
        else if (strcmp(key, "arcLineBias") == 0) t->arcLineBias = value;
        else if (strcmp(key, "spurPruning") == 0) t->spurPruning = (atoi(text) != 0);
        else if (strcmp(key, "slowMotion") == 0)  t->slowMotion = (atoi(text) != 0);
        else if (strcmp(key, "window") == 0)      sscanf(text, "%d %d", &t->windowWidth, &t->windowHeight);
        else if (strcmp(key, "legHidden") == 0)   t->scene.rocky.legHidden = (atoi(text) != 0);
        else if (strcmp(key, "bodyHidden") == 0)  t->scene.rocky.bodyHidden = (atoi(text) != 0);
        else
            for (int i = 0; i < count; i++)
                if (strcmp(key, table[i].key) == 0)
                    *(float*)(base + table[i].offset) = value;
    }

    int ok = (strokes >= 0 && strokes <= MAX_STROKES && allocTestStartStrokes(t, strokes, MAX_POINTS));
    for (int s = 0; ok && s < strokes; s++)
    {
        double w;
        unsigned long col;
        if (fscanf(f, "%d %lf %lu %d", &t->strokeStart[s], &w, &col, &t->strokeLay[s]) != 4) { ok = 0; break; }
        t->strokeWidth[s] = (float)w;
        t->strokeCol[s] = (COLORREF)col;
    }
    int pointFloats = 0;
    if (ok && (fscanf(f, " points=%d", &pointFloats) != 1 || pointFloats < 0 || pointFloats > MAX_POINTS)) ok = 0;
    for (int i = 0; ok && i + 1 < pointFloats; i += 2)
    {
        double x, y;
        if (fscanf(f, "%lf %lf", &x, &y) != 2) { ok = 0; break; }
        t->pts[i] = (float)x;
        t->pts[i + 1] = (float)y;
    }
    // A stroke must start inside the point list, or tracing would read past it
    for (int s = 0; ok && s < strokes; s++)
        if (t->strokeStart[s] < 0 || t->strokeStart[s] >= pointFloats
            || (s > 0 && t->strokeStart[s] < t->strokeStart[s - 1])) ok = 0;
    if (ok && (fscanf(f, " %15s", key) != 1 || strcmp(key, "END") != 0)) ok = 0;   // cut-off file
    if (ok && !(t->robotScale > 0.0f)) ok = 0;

    fclose(f);
    if (!ok) { freeTestStart(t); return 0; }
    t->pointCount = pointFloats;

    // the arc angles just came from the file: they are the new intent
    if (t->kind == ROBOT_KIND_ROCKY)      CLEAR_ROCKY_ARC_INTENTS(&t->scene.rocky);
    else if (t->kind == ROBOT_KIND_STILO) CLEAR_STILO_ARC_INTENTS(&t->scene.stilo);
    else                                  CLEAR_SEMNI_ARC_INTENTS(&t->scene.robot);
    t->scene.activeKind = t->kind;
    return 1;
}

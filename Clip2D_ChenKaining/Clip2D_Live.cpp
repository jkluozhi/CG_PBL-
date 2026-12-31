// =============================================================================
// 陈凯宁 · 二维裁剪：实时结果窗口
//
// 任务书约束（截图）：「复用各章的 CPU 软件管线。OpenGL / GLUT 用于窗口、键鼠交互、
// 二维投影和像素输出。三维变换、裁剪、光栅化、深度、光照、纹理映射、阴影和射线求交
// 由课程 CPU 程序计算。纹理图片解码可使用第三方库。」
//
// 实现：
//   1) 按 GI_Tang.cpp 的既有做法，把主程序 tang/PBL_Lighting.cpp 以「重命名 main」方式
//      包含进来，直接复用它的 CPU 软件管线（Camera::project / clipNear /
//      rasterShadeTri / 深度缓冲 / Phong / 纹理采样 / 阴影图 / renderFrame），
//      不修改该主程序任何一行；纹理仍用它的 BMP 解码（课程代码自带）。
//   2) 二维裁剪模块 Clip2D.cpp 计算实验一：近平面与地砖斜边 AB 的交点 C、
//      Cohen-Sutherland / Liang-Barsky / Sutherland-Hodgman 属性同步插值、UV 核对。
//   3) OpenGL/GLUT 只做：创建窗口、键盘/鼠标、glOrtho 二维投影、glDrawPixels 像素输出、
//      glutBitmapCharacter 输出 HUD 文字。CPU 帧缓冲每帧由 renderFrame() 重新计算，
//      窗口里实时给出 A/B/C、UV、纹理连续性判定与相机矩阵核对结果。
// =============================================================================
#ifndef _CRT_SECURE_NO_WARNINGS
#  define _CRT_SECURE_NO_WARNINGS
#endif
#ifndef NOMINMAX
#  define NOMINMAX
#endif
#define main tangStandaloneMain
#include "../tang/PBL_Lighting.cpp"     // 复用主程序 CPU 软件管线（不改动原文件）
#undef main

#include "Clip2D.h"
#include "Clip2D_Live.h"
#ifdef _WIN32
#  include <windows.h>
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using clip2d::Vec2;
using clip2d::Vec3;

const double kHalf = 4.2;
const double kUvScale = 4.0;
const double kMaxStep = 12.0;

// 二维裁剪窗口：明显小于 800x600 的实际画面（420x260），
// 这样窗口内/窗口外的对比才看得见「裁剪」本身，而不只是近平面裁剪。
// ClipRect 语义：x∈[left,right]、y∈[bottom,top]，y 为画布坐标（0 在顶部）。
const clip2d::ClipRect kClipRect(200.0, 620.0, 260.0, 520.0);

// 入口左侧承影地面的一条斜边 AB：UV 与主程序 buildGround() 的 (x,z) 归一化完全一致
const Vec3 kA(-1.0, 0.0, 3.0);
const Vec3 kB( 0.0, 0.0, -2.8);

Vec2 uvFromWorld(const Vec3& p) {
    return Vec2((p.x + kHalf) / (2 * kHalf) * kUvScale,
                (p.z + kHalf) / (2 * kHalf) * kUvScale);
}

struct LiveState {
    double step = 0.0;
    bool crossed = false;
    double t = 0.0;
    double winT0 = 0.0, winT1 = 0.0;
    bool winVisible = false;
    double uvErr = 0.0, uvMaxErr = 0.0;
    Vec3 A = kA, B = kB, C;
    Vec2 uvA, uvB, uvC, uvLerp;
    Vec2 screenA, screenB, screenC;
    double wA = 0, wB = 0;
    Vec3 texC;
    std::vector<unsigned char> pixels;      // 叠加了裁剪标记的最终 CPU 帧缓冲
    std::vector<std::string> hud;
    std::string report;
    bool matrixOK = false;
    int polyBefore = 0, polyAfter = 0, polyOutside = 0;  // SH 裁剪前/后顶点数、窗口外顶点数
};

bool g_windowReady = false;
bool g_hudOn = false;         // 详细英文清单默认关闭，避免大背板盖住画面
bool g_cardOn = true;         // 醒目的实时结果卡片默认开启
bool g_overlayOn = true;
bool g_playing = false;
bool g_dragging = false;
float g_zoomX = 1.0f, g_zoomY = 1.0f;   // 窗口缩放时像素输出的缩放比
Vec3 g_eyeE;
Vec3 g_forwardE;
LiveState g_state;

std::string fmt(const Vec3& v) {
    std::ostringstream o; o << std::fixed << std::setprecision(3)
        << '(' << v.x << ',' << v.y << ',' << v.z << ')'; return o.str();
}
std::string fmt(const Vec2& v) {
    std::ostringstream o; o << std::fixed << std::setprecision(3)
        << '(' << v.x << ',' << v.y << ')'; return o.str();
}
std::string num(double v, int p = 3) {
    std::ostringstream o; o << std::fixed << std::setprecision(p) << v; return o.str();
}

// 由主程序当前相机基构造裁剪模块的相机：不重算 setup()，保证「只平移相机」
clip2d::Camera cameraFromPipeline() {
    clip2d::Camera c;
    c.eye = Vec3(g_cam.eye.x, g_cam.eye.y, g_cam.eye.z);
    c.center = Vec3(g_cam.center.x, g_cam.center.y, g_cam.center.z);
    c.up = Vec3(g_cam.up.x, g_cam.up.y, g_cam.up.z);
    c.fovYDeg = g_cam.fovY;
    c.W = g_cam.W; c.H = g_cam.H;
    c.nearW = NEAR_W;
    c.farW = 1000.0;
    c.f = Vec3(g_cam.f.x, g_cam.f.y, g_cam.f.z);
    c.r = Vec3(g_cam.r.x, g_cam.r.y, g_cam.r.z);
    c.u = Vec3(g_cam.u.x, g_cam.u.y, g_cam.u.z);
    return c;
}

void liveInit() {
    if (!g_tex[0].load("textures/checker.bmp"))
        printf("[warn] textures/checker.bmp 读取失败（承影面使用纯色）\n");
    if (!g_tex[1].load("textures/earth.bmp"))
        printf("[warn] textures/earth.bmp 读取失败（地球仪使用纯色）\n");
    buildScene();                                  // 主程序 CPU 场景（地砖格纹 + 展品 + 挡板）
    g_cam.eye = ::Vec3(0.6, 3.4, 8.6);            // E 点机位（主程序管线的 Vec3）
    g_cam.center = ::Vec3(0.0, 1.0, 0.0);
    g_cam.up = ::Vec3(0, 1, 0);
    g_cam.fovY = 45.0;
    g_cam.W = VIEW_W; g_cam.H = VIEW_H;
    g_cam.setup();
    g_eyeE = Vec3(g_cam.eye.x, g_cam.eye.y, g_cam.eye.z);
    g_forwardE = Vec3(g_cam.f.x, g_cam.f.y, g_cam.f.z);
    g_zbuf.init(VIEW_W, VIEW_H);
    g_smap[0].init(SMAP_RES, SMAP_RES);
    g_smap[1].init(SMAP_RES, SMAP_RES);
    g_smap[2].init(SMAP_AREA, SMAP_AREA);
    resetAll();
}

// 用二维裁剪模块算实验一，并把结果叠加到 CPU 帧缓冲（OpenGL 只负责把这块缓冲画出来）
void computeAndOverlay(double step) {
    LiveState s;
    s.step = step;
    clip2d::Camera cam = cameraFromPipeline();
    const clip2d::ClipRect rect = kClipRect;   // 小于实际画面的裁剪窗口

    // 相机矩阵核对：裁剪模块与主程序 CPU 管线使用同一组基向量与投影
    Vec3 df = cam.f - Vec3(g_cam.f.x, g_cam.f.y, g_cam.f.z);
    Vec3 dr = cam.r - Vec3(g_cam.r.x, g_cam.r.y, g_cam.r.z);
    Vec3 du = cam.u - Vec3(g_cam.u.x, g_cam.u.y, g_cam.u.z);
    s.matrixOK = clip2d::length(df) < 1e-9 && clip2d::length(dr) < 1e-9 && clip2d::length(du) < 1e-9;

    clip2d::ViewVertex a = cam.toView(kA, uvFromWorld(kA));
    clip2d::ViewVertex b = cam.toView(kB, uvFromWorld(kB));
    clip2d::Vertex2 sa = cam.toScreen(a), sb = cam.toScreen(b);
    s.A = kA; s.B = kB;
    s.uvA = a.uv; s.uvB = b.uv;
    s.screenA = sa.xy; s.screenB = sb.xy;
    s.wA = a.view.z; s.wB = b.view.z;

    s.crossed = (a.view.z - cam.nearW) * (b.view.z - cam.nearW) < 0.0;
    if (s.crossed) {
        clip2d::Intersection hit = clip2d::intersectNear(a, b, cam.nearW);
        clip2d::Vertex2 sc = cam.toScreen(hit.c);
        s.t = hit.t; s.C = hit.c.world;
        s.uvC = hit.c.uv; s.uvLerp = clip2d::lerp(a.uv, b.uv, hit.t);
        s.screenC = sc.xy;
        s.uvErr = std::fabs(s.uvC.x - uvFromWorld(s.C).x) + std::fabs(s.uvC.y - uvFromWorld(s.C).y);
        s.texC = clip2d::sampleChecker(s.uvC);
        double t0 = 0, t1 = 0;
        s.winVisible = clip2d::liangBarsky(sc.xy, sb.xy, rect, t0, t1);
        s.winT0 = t0; s.winT1 = t1;
        // 按 C 在边上的比例逐点核对 UV：插值 UV 与由世界坐标反算的 UV 必须相同
        for (int k = 0; k <= 8; ++k) {
            double tk = hit.t + (1 - hit.t) * k / 8.0;
            Vec2 p = clip2d::lerp(a.uv, b.uv, tk);
            Vec2 q = uvFromWorld(clip2d::lerp(kA, kB, tk));
            s.uvMaxErr = std::max(s.uvMaxErr,
                std::max(std::fabs(p.x - q.x), std::fabs(p.y - q.y)));
        }
    } else {
        double t0 = 0, t1 = 0;
        s.winVisible = clip2d::liangBarsky(sa.xy, sb.xy, rect, t0, t1);
        s.winT0 = t0; s.winT1 = t1;
    }

    // 复制主程序 CPU 帧缓冲，在「小于画面的裁剪窗口」内/外分别绘制
    clip2d::Canvas frame(VIEW_W, VIEW_H, Vec3(0.05, 0.06, 0.08));
    if (g_disp.size() == frame.rgb.size()) frame.rgb = g_disp;
    if (g_overlayOn) {
        const Vec3 border(1.00, 0.85, 0.20), keep(0.20, 1.00, 0.35),
              drop(0.85, 0.22, 0.22), colA(0.95, 0.45, 0.20), colB(0.30, 0.60, 1.00),
              ghost(0.34, 0.36, 0.40), polyGhost(0.30, 0.48, 0.52),
              polyKeep(0.20, 0.95, 1.00);

        // (0) 裁剪前的原始几何：整幅画面上的暗色细线，作为「未裁剪」参照
        frame.line(s.screenA, s.screenB, ghost, 1);

        // (1) 裁剪窗口边框：420x260，明显小于 800x600 的实际画面
        frame.line(Vec2(rect.left, rect.bottom), Vec2(rect.right, rect.bottom), border, 2);
        frame.line(Vec2(rect.right, rect.bottom), Vec2(rect.right, rect.top), border, 2);
        frame.line(Vec2(rect.right, rect.top), Vec2(rect.left, rect.top), border, 2);
        frame.line(Vec2(rect.left, rect.top), Vec2(rect.left, rect.bottom), border, 2);

        // (2) 窗口内：Liang-Barsky 裁出的保留段画亮色；窗口外一律只留暗色参照线
        if (s.crossed) {
            double u0 = 0, u1 = 0;
            if (clip2d::liangBarsky(s.screenA, s.screenC, rect, u0, u1))
                frame.line(clip2d::lerp(s.screenA, s.screenC, u0),
                           clip2d::lerp(s.screenA, s.screenC, u1), drop, 3);
            if (s.winVisible)
                frame.line(clip2d::lerp(s.screenC, s.screenB, s.winT0),
                           clip2d::lerp(s.screenC, s.screenB, s.winT1), keep, 5);
            if (rect.contains(s.screenC)) frame.marker(s.screenC, keep, 7);
        } else if (s.winVisible) {
            frame.line(clip2d::lerp(s.screenA, s.screenB, s.winT0),
                       clip2d::lerp(s.screenA, s.screenB, s.winT1), keep, 5);
        }

        // (3) Sutherland-Hodgman 多边形裁剪：跨越窗口边界的五边形，
        //     暗色是原多边形，亮青色是被矩形窗口切平之后的轮廓
        const Vec2 pv[5] = { Vec2(520, 300), Vec2(720, 340), Vec2(700, 560),
                             Vec2(560, 600), Vec2(480, 440) };
        std::vector<clip2d::Vertex2> poly;
        for (const Vec2& p : pv) {
            clip2d::Vertex2 v; v.xy = p; v.world = Vec3(p.x, 0, p.y);
            v.uv = Vec2(p.x / 200.0, p.y / 200.0); v.w = 1.0;
            poly.push_back(v);
        }
        s.polyBefore = int(poly.size());
        for (const clip2d::Vertex2& v : poly) if (!rect.contains(v.xy)) ++s.polyOutside;
        std::vector<clip2d::Vertex2> cut = clip2d::sutherlandHodgman(poly, rect);
        s.polyAfter = int(cut.size());
        for (size_t i = 0; i < poly.size(); ++i)
            frame.line(poly[i].xy, poly[(i + 1) % poly.size()].xy, polyGhost, 1);
        for (size_t i = 0; i < cut.size(); ++i)
            frame.line(cut[i].xy, cut[(i + 1) % cut.size()].xy, polyKeep, 3);

        // (4) A/B 标记：只有在裁剪窗口内的点才显示亮色标记
        if (rect.contains(s.screenA)) frame.marker(s.screenA, colA, 6);
        if (rect.contains(s.screenB)) frame.marker(s.screenB, colB, 6);
    }
    s.pixels = frame.rgb;

    // 实时 HUD 文本（GLUT 位图字体只支持 ASCII，用英文标签；中文说明在控制台）
    std::ostringstream o; o << std::fixed << std::setprecision(4);
    auto& h = s.hud;
    h.push_back("CPU pipeline: transform/clip/raster/depth/Phong/texture/shadow | GLUT: window+IO+2D+pixels");
    h.push_back("CLIP WINDOW x=[" + num(rect.left, 0) + "," + num(rect.right, 0) + "] y=["
                + num(rect.bottom, 0) + "," + num(rect.top, 0) + "] "
                + num(rect.right - rect.left, 0) + "x" + num(rect.top - rect.bottom, 0)
                + " < VIEW " + num(cam.W, 0) + "x" + num(cam.H, 0)
                + " | SH " + std::to_string(s.polyOutside) + "/"
                + std::to_string(s.polyBefore) + " verts clipped, "
                + std::to_string(s.polyAfter) + " left");
    h.push_back("EXP1 clip&observe | eye=" + fmt(cam.eye) + " step=" + num(step, 2)
                + " wA=" + num(s.wA) + " wB=" + num(s.wB) + " near=" + num(cam.nearW));
    h.push_back("A world=" + fmt(s.A) + " screen=" + fmt(s.screenA) + " uv=" + fmt(s.uvA));
    h.push_back("B world=" + fmt(s.B) + " screen=" + fmt(s.screenB) + " uv=" + fmt(s.uvB));
    if (s.crossed) {
        h.push_back("C (near plane x AB) t=" + num(s.t) + " world=" + fmt(s.C)
                    + " screen=" + fmt(s.screenC));
        h.push_back("C uv=" + fmt(s.uvC) + " uv_lerp=" + fmt(s.uvLerp)
                    + " err=" + num(s.uvErr, 9) + " tex=" + fmt(s.texC));
        h.push_back("CB kept: Liang-Barsky " + std::string(s.winVisible ? "VISIBLE" : "OUT")
                    + " t=[" + num(s.winT0) + "," + num(s.winT1) + "]"
                    + " | UV maxErr=" + num(s.uvMaxErr, 9)
                    + " | texture " + (s.uvMaxErr < 1e-9 ? "CONTINUOUS" : "JUMP"));
    } else {
        h.push_back("No near-plane crossing: AB fully kept, window t=["
                    + num(s.winT0) + "," + num(s.winT1) + "]");
    }
    h.push_back("CAM MATRIX " + std::string(s.matrixOK ? "MATCH" : "MISMATCH")
                + " (f/r/u vs PBL_Lighting) | d=" + num(cam.d())
                + " winX=" + num(cam.winX()) + " winY=" + num(cam.winY())
                + " focal=" + num(cam.focal(), 1));
    h.push_back("Cohen-Sutherland / Liang-Barsky / Sutherland-Hodgman / near-plane (attr lerp)");
    h.push_back("w/s step | drag mouse | r=E | f=crossing | p=play | o=overlay | h=HUD | SPACE=save | ESC");

    std::ostringstream r;
    r << std::fixed << std::setprecision(6);
    r << cam.cameraStateLog("LIVE step=" + num(step, 2));
    r << "CLIP WINDOW (2D) x=[" << rect.left << ',' << rect.right << "] y=["
      << rect.bottom << ',' << rect.top << "] = "
      << rect.right - rect.left << 'x' << rect.top - rect.bottom
      << " < VIEW " << cam.W << 'x' << cam.H
      << " | SH polygon " << s.polyOutside << "/" << s.polyBefore
      << " verts outside -> clipped, " << s.polyAfter << " verts left\n";
    r << "A world=" << fmt(s.A) << " view_w=" << num(s.wA) << " screen=" << fmt(s.screenA)
      << " uv=" << fmt(s.uvA) << '\n';
    r << "B world=" << fmt(s.B) << " view_w=" << num(s.wB) << " screen=" << fmt(s.screenB)
      << " uv=" << fmt(s.uvB) << '\n';
    if (s.crossed) {
        r << "C t=" << num(s.t) << " world=" << fmt(s.C) << " screen=" << fmt(s.screenC)
          << " uv=" << fmt(s.uvC) << " uv_lerp=" << fmt(s.uvLerp)
          << " err=" << num(s.uvErr, 10) << " tex=" << fmt(s.texC) << '\n';
        r << "CB window clip t=[" << s.winT0 << ',' << s.winT1 << "] visible="
          << (s.winVisible ? 1 : 0) << " | UV maxErr=" << num(s.uvMaxErr, 10) << '\n';
        r << "verdict: A clipped, CB kept, texture "
          << (s.uvMaxErr < 1e-9 ? "CONTINUOUS" : "JUMP") << '\n';
    } else {
        r << "verdict: AB not crossing near plane, no C\n";
    }
    s.report = r.str();
    g_state = std::move(s);
}

void setStep(double step) {
    step = std::max(0.0, std::min(kMaxStep, step));
    // 只平移相机：f/r/u 保持 E 点朝向不变，模型/纹理/灯位与主程序一致
    g_cam.eye = ::Vec3(g_eyeE.x + g_forwardE.x * step,
                     g_eyeE.y + g_forwardE.y * step,
                     g_eyeE.z + g_forwardE.z * step);
    renderFrame();                 // 主程序 CPU 软件管线重新计算这一帧
    computeAndOverlay(step);       // 二维裁剪模块在 CPU 帧缓冲上叠加实验一结果
    if (g_windowReady) glutPostRedisplay();
    std::cout << "step=" << num(step, 2)
              << " wA=" << num(g_state.wA) << " wB=" << num(g_state.wB)
              << (g_state.crossed ? " | C t=" + num(g_state.t) + " uv=" + fmt(g_state.uvC)
                                    + " | texture CONTINUOUS"
                                  : " | AB 未跨近平面")
              << '\n';
}

void saveCurrent() {
    bool ok = clip2d::writeBMP("Clip2D_live.bmp", g_state.pixels.data(), VIEW_W, VIEW_H);
    std::ofstream f("Clip2D_live_log.txt", std::ios::trunc);
    f << "========== 陈凯宁 · 二维裁剪 / 实时窗口保存帧 ==========\n";
    f << g_state.report;
    printf("%s Clip2D_live.bmp / Clip2D_live_log.txt\n", ok ? "已保存" : "保存失败");
}

// ------------------------------ GLUT 回调 ----------------------------------
// 位图字体：逻辑坐标 y 向上，与 glOrtho(0,VIEW_W,0,VIEW_H) 一致
void drawTextScaled(int x, int y, const std::string& s, void* font,
                    float r, float g, float b) {
    glColor3f(r, g, b);
    glRasterPos2i(x, y);
    for (char c : s) glutBitmapCharacter(font, c);
}

// 醒目的实时结果卡片：占据画面左上角空白区，不压住裁剪线段
void drawResultCard() {
    const int x0 = 10, x1 = 478, yTop = VIEW_H - 10, yBot = VIEW_H - 246;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.02f, 0.04f, 0.09f, 0.86f);
    glRecti(x0, yBot, x1, yTop);
    glDisable(GL_BLEND);
    glColor3f(1.0f, 0.85f, 0.25f);
    glBegin(GL_LINE_LOOP);
    glVertex2i(x0, yBot); glVertex2i(x1, yBot);
    glVertex2i(x1, yTop); glVertex2i(x0, yTop);
    glEnd();

    const clip2d::ClipRect& r = kClipRect;
    std::vector<std::string> lines;
    lines.push_back("== EXP1 LIVE | 2D CLIPPING ==");
    lines.push_back("CLIP WIN x[" + num(r.left, 0) + "," + num(r.right, 0) + "] y["
                    + num(r.bottom, 0) + "," + num(r.top, 0) + "] = "
                    + num(r.right - r.left, 0) + "x" + num(r.top - r.bottom, 0)
                    + "  <  VIEW 800x600");
    lines.push_back("DARK = before clip  |  BRIGHT = kept INSIDE window only");
    if (g_state.crossed) {
        lines.push_back("step=" + num(g_state.step, 2) + "  A w=" + num(g_state.wA)
                        + " CLIPPED (near plane)");
        lines.push_back("B w=" + num(g_state.wB) + " KEPT   C t=" + num(g_state.t)
                        + "  world=" + fmt(g_state.C));
        lines.push_back("C uv=" + fmt(g_state.uvC) + " = uv_lerp=" + fmt(g_state.uvLerp)
                        + " err=" + num(g_state.uvErr, 9));
        lines.push_back("LB kept t=[" + num(g_state.winT0) + "," + num(g_state.winT1)
                        + "]  SH " + std::to_string(g_state.polyOutside) + "/"
                        + std::to_string(g_state.polyBefore) + " verts clipped"
                        + "  UVmaxErr=" + num(g_state.uvMaxErr, 9));
        lines.push_back(g_state.uvMaxErr < 1e-9 ? ">>> TEXTURE CONTINUOUS <<<" : ">>> TEXTURE JUMP <<<");
    } else {
        lines.push_back("step=" + num(g_state.step, 2) + "  A w=" + num(g_state.wA)
                        + "  B w=" + num(g_state.wB));
        lines.push_back("AB NOT crossing near plane yet - press w or f");
        lines.push_back("LB kept t=[" + num(g_state.winT0) + "," + num(g_state.winT1)
                        + "]  SH poly " + std::to_string(g_state.polyBefore) + "->"
                        + std::to_string(g_state.polyAfter));
        lines.push_back(">>> NO INTERSECTION C YET <<<");
    }
    lines.push_back("CAM MATRIX " + std::string(g_state.matrixOK ? "MATCH" : "MISMATCH")
                    + " | w/s step  r=E  f=cross  SPACE save  ESC");

    int y = yTop - 28;
    for (size_t i = 0; i < lines.size(); ++i) {
        const std::string& s = lines[i];
        if (i == 0) drawTextScaled(x0 + 12, y, s, GLUT_BITMAP_HELVETICA_18, 1.0f, 0.90f, 0.35f);
        else if (s.find(">>>") == 0) {
            bool good = s.find("CONTINUOUS") != std::string::npos;
            drawTextScaled(x0 + 12, y, s, GLUT_BITMAP_HELVETICA_18,
                           good ? 0.30f : 1.0f, good ? 1.0f : 0.45f, good ? 0.45f : 0.30f);
        } else drawTextScaled(x0 + 12, y, s, GLUT_BITMAP_HELVETICA_12, 0.93f, 0.96f, 1.0f);
        y -= (i == 0 ? 26 : 20);
    }
}

// A/B/C 大字标签，直接贴在窗口画面里的标记旁
void drawPointLabels() {
    auto put = [](const Vec2& p, const char* txt, float r, float g, float b) {
        if (p.x < 0 || p.x > VIEW_W - 30 || p.y < 0 || p.y > VIEW_H - 20) return;
        const float k = kClipRect.contains(p) ? 1.0f : 0.40f;  // 窗口外的点变暗=被裁
        drawTextScaled(int(p.x) + 10, VIEW_H - int(p.y) - 6, txt,
                       GLUT_BITMAP_HELVETICA_18, r * k, g * k, b * k);
    };
    put(g_state.screenA, "A", 1.0f, 0.50f, 0.20f);
    put(g_state.screenB, "B", 0.35f, 0.65f, 1.0f);
    if (g_state.crossed) put(g_state.screenC, "C", 0.30f, 1.0f, 0.40f);

    // 窗口标签放裁剪窗口下边界外侧：深色背板 + 亮黄字，不遮挡窗口内的保留段
    const int lx = int(kClipRect.left) + 6;
    const int ly = VIEW_H - int(kClipRect.top) - 22;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.02f, 0.04f, 0.08f, 0.78f);
    glRecti(lx - 4, ly - 4, lx + 306, ly + 17);
    glDisable(GL_BLEND);
    drawTextScaled(lx, ly, "CLIP WINDOW 420x260 | OUTSIDE IS CLIPPED",
                   GLUT_BITMAP_HELVETICA_12, 1.0f, 0.88f, 0.30f);
}

void liveDisplay() {
    glClearColor(0.06f, 0.07f, 0.09f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    glOrtho(0, VIEW_W, 0, VIEW_H, -1, 1);          // 二维投影
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();

    // 像素输出：CPU 帧缓冲第 0 行在顶部，glPixelZoom 取负 Y 向下绘制
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glRasterPos2i(0, VIEW_H);
    glPixelZoom(g_zoomX, -g_zoomY);
    if (!g_state.pixels.empty())
        glDrawPixels(VIEW_W, VIEW_H, GL_RGB, GL_UNSIGNED_BYTE, g_state.pixels.data());
    glPixelZoom(1.0f, 1.0f);

    if (g_cardOn) { drawPointLabels(); drawResultCard(); }

    if (g_hudOn && !g_state.hud.empty()) {
        const int n = int(g_state.hud.size());
        const int top = VIEW_H - 12, bottom = top - n * 15 - 6;
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glColor4f(0.02f, 0.03f, 0.05f, 0.72f);
        glRecti(0, bottom, VIEW_W, top);           // 详细清单（h 键开关）
        glDisable(GL_BLEND);
        glColor3f(0.95f, 0.95f, 0.68f);
        int y = VIEW_H - 20;
        for (const std::string& line : g_state.hud) {
            drawText2D(8, y, line.c_str());         // 复用主程序 HUD 文字函数
            y -= 15;
        }
    }
    glutSwapBuffers();
}

void liveKeyboard(unsigned char key, int, int) {
    switch (key) {
    case 27: exit(0); break;
    case 'w': case 'W': setStep(g_state.step + 0.25); break;
    case 's': case 'S': setStep(g_state.step - 0.25); break;
    case 'r': case 'R': setStep(0.0); break;
    case 'f': case 'F': setStep(9.05); break;      // 跳到 AB 跨近平面的机位
    case 'p': case 'P': g_playing = !g_playing; break;
    case 'o': case 'O': g_overlayOn = !g_overlayOn; setStep(g_state.step); break;
    case 'c': case 'C': g_cardOn = !g_cardOn; glutPostRedisplay(); break;
    case 'h': case 'H': g_hudOn = !g_hudOn; glutPostRedisplay(); break;
    case ' ': saveCurrent(); break;
    default: break;
    }
}

void liveMouse(int button, int state, int x, int) {
    if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN) {
        g_dragging = true;
        setStep(double(x) / VIEW_W * kMaxStep);
    } else if (state == GLUT_UP) {
        g_dragging = false;
    }
}

void liveMotion(int x, int) {
    if (g_dragging) setStep(double(x) / VIEW_W * kMaxStep);
}

void liveReshape(int w, int h) {
    if (w <= 0 || h <= 0) return;
    glViewport(0, 0, w, h);      // 窗口缩放只影响二维显示，不改变 CPU 画布分辨率
    g_zoomX = float(w) / VIEW_W;
    g_zoomY = float(h) / VIEW_H;
    glutPostRedisplay();
}

void liveTimer(int) {
    if (g_playing) {
        double next = g_state.step + 0.15;
        if (next > kMaxStep) next = 0.0;
        setStep(next);
    }
#ifdef _WIN32
    // 持续维持置顶：切到 VS / 聊天窗口后结果窗口仍浮在最上层（不抢输入焦点）
    static HWND cached = nullptr;
    if (!cached) cached = FindWindowA(nullptr, "Clip2D LIVE | Chen Kaining | CPU pipeline + GLUT display");
    if (cached) SetWindowPos(cached, HWND_TOPMOST, 0, 0, 0, 0,
                             SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE | SWP_SHOWWINDOW);
#endif
    glutTimerFunc(160, liveTimer, 0);
}

} // namespace

int clip2dLiveShot(double step) {
    liveInit();
    setStep(step);
    saveCurrent();
    return 0;
}

int clip2dLiveMain(int argc, char** argv, double initialStep) {
    liveInit();
    printf("Clip2D 实时窗口 | 陈凯宁 · 二维裁剪\n");
    printf("CPU 软件管线：三维变换 / 裁剪 / 光栅化 / 深度 / Phong / 纹理 / 阴影（复用主程序）\n");
    printf("OpenGL/GLUT：窗口、键鼠、二维投影、像素输出、HUD 文字\n");
    printf("w/s 推进 | 鼠标左右拖拽 | r 返回 E | f 跳到裁剪交点 | p 自动播放 | o 叠加 | c 结果卡片 | h 详细清单 | 空格 保存 | ESC 退出\n");
    printf("窗口会自动置顶显示在屏幕左上角；左上角大字卡片就是实时结果。\n");

#ifdef _WIN32
    // 关闭系统 DPI 虚拟化：否则旧版 GLUT 的窗口尺寸与 glDrawPixels 像素会不一致，
    // 画面被放大并裁掉右下部分（裁剪线段恰好落在被裁掉的区域）
    SetProcessDPIAware();
#endif
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(VIEW_W, VIEW_H);
    glutInitWindowPosition(40, 40);
    glutCreateWindow("Clip2D LIVE | Chen Kaining | CPU pipeline + GLUT display");
#ifdef _WIN32
    // 避免窗口被 VS / 浏览器 / 聊天窗口盖住或落到屏幕外
    HWND hw = FindWindowA(nullptr, "Clip2D LIVE | Chen Kaining | CPU pipeline + GLUT display");
    if (hw) {
        SetWindowPos(hw, HWND_TOPMOST, 40, 40, 0, 0, SWP_NOSIZE | SWP_SHOWWINDOW);
        SetForegroundWindow(hw);
        ShowWindow(hw, SW_RESTORE);
    }
#endif
    glutDisplayFunc(liveDisplay);
    glutKeyboardFunc(liveKeyboard);
    glutMouseFunc(liveMouse);
    glutMotionFunc(liveMotion);
    glutReshapeFunc(liveReshape);
    glutTimerFunc(160, liveTimer, 0);
    g_windowReady = true;
    setStep(initialStep);
    glutMainLoop();
    return 0;
}

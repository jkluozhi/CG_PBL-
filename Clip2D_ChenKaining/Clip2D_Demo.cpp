// =============================================================================
// 陈凯宁 · 二维裁剪 —— 实验一演示入口（对照实验一：几何与纹理 / 裁剪与观察）
//
// 用法（VS 中打开 Clip2D.sln，Release x64 按 F5；产物写到程序运行目录）：
//   Clip2D.exe              自动寻找推进距离，生成 E、F 两张画面 + Clip2D_log.txt
//   Clip2D.exe --test       无窗口自测，成功输出 PASS
//   Clip2D.exe --step 7.5   指定 E→F 的推进距离
//   Clip2D.exe --interactive w/s 推进、r 一键返回 E、空格保存、Esc 退出
//
// 只移动相机；模型（格纹地砖）、纹理、灯位均不变（灯位不参与此实验的裁剪计算）。
// 不修改仓库中任何既有源码；相机参数只读取 PBL_Lighting.cpp / GI.cpp 的既有约定。
// =============================================================================
#include "Clip2D.h"
#include "Clip2D_Live.h"
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <conio.h>
#endif

using namespace clip2d;

namespace {

const double kHalf = 4.2;        // 承影地面半宽（与 PBL_Lighting.cpp buildGround 一致）
const double kUvScale = 4.0;     // 棋盘 UV 缩放（与 mat.uvScale 一致）

// 地面 UV：由世界坐标 (x,z) 归一化，保证裁剪交点 C 的 UV 与边上比例严格一致
Vec2 uvFromWorld(const Vec3& p) {
    return Vec2((p.x + kHalf) / (2.0 * kHalf) * kUvScale,
                (p.z + kHalf) / (2.0 * kHalf) * kUvScale);
}

// 入口左侧承影地面的一条斜边 AB（跨格纹接缝；A 靠近入口侧，推进后先跨过近平面，
// B 向展厅内延伸，保证推进后 CB 仍有一段落在视口内可直接观察纹理连续性）
const Vec3 kA(-1.0, 0.0,  3.0);
const Vec3 kB( 0.0, 0.0, -2.8);

std::string fmt(const Vec3& v) {
    std::ostringstream os; os << std::fixed << std::setprecision(4)
        << '(' << v.x << ',' << v.y << ',' << v.z << ')'; return os.str();
}
std::string fmt(const Vec2& v) {
    std::ostringstream os; os << std::fixed << std::setprecision(4)
        << '(' << v.x << ',' << v.y << ')'; return os.str();
}
std::string num(double v, int p = 6) {
    std::ostringstream os; os << std::fixed << std::setprecision(p) << v; return os.str();
}

Camera cameraE() {
    Camera c;
    c.eye = Vec3(0.6, 3.4, 8.6);       // E 点机位（与 PBL_Lighting.cpp / GI.cpp 对齐）
    c.center = Vec3(0.0, 1.0, 0.0);
    c.up = Vec3(0.0, 1.0, 0.0);
    c.fovYDeg = 45.0;
    c.W = 800; c.H = 600;
    c.nearW = 0.1;                     // NEAR_W
    c.farW = 1000.0;
    c.setup();
    return c;
}

// 沿 E→F 方向只平移相机：朝向、投影、模型、纹理、灯位都不变
Camera cameraAt(const Camera& E, double step) {
    Camera c = E;
    c.eye = E.eye + E.f * step;
    // f/r/u 与 E 完全相同（相机只做平移，不做旋转）
    return c;
}

// 找到使 A 在近平面后、B 在近平面前，且交点 C 尽量落在边中部的推进距离
double findAdvance(const Camera& E) {
    double best = -1.0, bestScore = 1e30;
    for (double s = 0.0; s <= 14.0; s += 0.05) {
        Camera c = cameraAt(E, s);
        ViewVertex a = c.toView(kA, uvFromWorld(kA));
        ViewVertex b = c.toView(kB, uvFromWorld(kB));
        double wa = a.view.z, wb = b.view.z;
        if (!(wa < c.nearW && wb > c.nearW)) continue;
        double t = (c.nearW - wa) / (wb - wa);
        double score = std::fabs(t - 0.5);
        if (score < bestScore) { bestScore = score; best = s; }
    }
    return best;
}

std::vector<ViewVertex> groundTriangle(const Camera& cam, int which) {
    Vec3 p[4] = { Vec3(-kHalf, 0, -kHalf), Vec3(-kHalf, 0, kHalf),
                  Vec3( kHalf, 0,  kHalf), Vec3( kHalf, 0, -kHalf) };
    int idx[2][3] = { {0, 1, 2}, {0, 2, 3} };
    std::vector<ViewVertex> v;
    for (int k = 0; k < 3; ++k) v.push_back(cam.toView(p[idx[which][k]], uvFromWorld(p[idx[which][k]])));
    return v;
}

struct FrameInfo {
    bool crossed = false;
    double t = 0.0;
    double windowT0 = 0.0, windowT1 = 0.0;
    bool windowVisible = false;
    double uvMaxError = 0.0;
    std::string report;
};

Canvas renderFrame(const Camera& cam, const ClipRect& rect, const std::string& tag,
                   double step, FrameInfo& info) {
    Canvas canvas(cam.W, cam.H, Vec3(0.05, 0.06, 0.08));
    std::ostringstream os;
    os << std::fixed << std::setprecision(6);
    os << cam.cameraStateLog(tag);
    os << "推进距离 step=" << step << "（E→F 方向，仅平移相机）\n";

    // 1) 承影地面：近平面裁剪 + 屏幕二维窗口裁剪 + 透视校正 UV 光栅化
    size_t polyCount[2] = {0, 0};
    for (int ti = 0; ti < 2; ++ti) {
        std::vector<ViewVertex> tri = groundTriangle(cam, ti);
        std::vector<Vertex2> poly = clipTriangle(cam, tri.data(), rect);
        polyCount[ti] = poly.size();
        for (size_t k = 1; k + 1 < poly.size(); ++k)
            canvas.fillTri(poly[0], poly[k], poly[k + 1]);
    }
    os << "地面两个三角形经 近平面+Sutherland-Hodgman 后顶点数: "
       << polyCount[0] << ", " << polyCount[1] << '\n';

    // 裁剪窗口边框
    const Vec3 border(0.95, 0.85, 0.20);
    canvas.line(Vec2(rect.left, rect.bottom), Vec2(rect.right, rect.bottom), border);
    canvas.line(Vec2(rect.right, rect.bottom), Vec2(rect.right, rect.top), border);
    canvas.line(Vec2(rect.right, rect.top), Vec2(rect.left, rect.top), border);
    canvas.line(Vec2(rect.left, rect.top), Vec2(rect.left, rect.bottom), border);

    // 2) 观察空间中的 A、B
    ViewVertex a = cam.toView(kA, uvFromWorld(kA));
    ViewVertex b = cam.toView(kB, uvFromWorld(kB));
    Vertex2 sa = cam.toScreen(a), sb = cam.toScreen(b);
    os << "A world=" << fmt(kA) << " view=(xv,yv,w)" << fmt(a.view)
       << " screen=" << fmt(sa.xy) << " uv=" << fmt(a.uv) << '\n';
    os << "B world=" << fmt(kB) << " view=(xv,yv,w)" << fmt(b.view)
       << " screen=" << fmt(sb.xy) << " uv=" << fmt(b.uv) << '\n';

    const Vec3 colA(0.95, 0.45, 0.20), colB(0.30, 0.60, 1.00), colC(0.25, 0.95, 0.35);
    bool crossed = (a.view.z - cam.nearW) * (b.view.z - cam.nearW) < 0.0;
    info.crossed = crossed;
    if (crossed) {
        // 3) 近平面与 AB 的交点 C：A 端裁去，保留 CB
        Intersection hit = intersectNear(a, b, cam.nearW);
        Vertex2 sc = cam.toScreen(hit.c);
        info.t = hit.t;
        os << "C（近平面与 AB 的交点）t=" << num(hit.t)
           << " world=" << fmt(hit.c.world) << " view=(xv,yv,w)" << fmt(hit.c.view)
           << " screen=" << fmt(sc.xy) << " uv=" << fmt(hit.c.uv) << '\n';
        os << "C_uv_按边上比例插值 = uvA + t*(uvB-uvA) = " << fmt(lerp(a.uv, b.uv, hit.t)) << '\n';
        os << "C_uv_由世界坐标反算 = " << fmt(uvFromWorld(hit.c.world)) << '\n';
        os << "C_uv_误差 = " << num(std::fabs(hit.c.uv.x - uvFromWorld(hit.c.world).x)
                                 + std::fabs(hit.c.uv.y - uvFromWorld(hit.c.world).y), 10) << '\n';

        // 4) 保留段 CB 再经二维窗口裁剪（Liang–Barsky / Cohen–Sutherland 互为校验）
        double t0 = 0, t1 = 0;
        bool visibleLB = liangBarsky(sc.xy, sb.xy, rect, t0, t1);
        Vec2 c0, c1; double cs0 = 0, cs1 = 0;
        bool visibleCS = cohenSutherland(sc.xy, sb.xy, rect, c0, c1, cs0, cs1);
        info.windowVisible = visibleLB; info.windowT0 = t0; info.windowT1 = t1;
        os << "保留段 CB 的二维窗口裁剪: Liang-Barsky " << (visibleLB ? "可见" : "不可见")
           << " t=[" << num(t0) << ',' << num(t1) << "]  Cohen-Sutherland "
           << (visibleCS ? "可见" : "不可见") << " t=[" << num(cs0) << ',' << num(cs1) << "]\n";
        if (visibleLB) {
            Vec2 q0 = lerp(sc.xy, sb.xy, t0), q1 = lerp(sc.xy, sb.xy, t1);
            canvas.line(q0, q1, colC, 3);
            os << "  屏幕保留段: " << fmt(q0) << " -> " << fmt(q1) << '\n';
        }
        // 被裁去的 AC 段（通常已在窗口外，仅作对照）
        double u0 = 0, u1 = 0;
        if (liangBarsky(sa.xy, sc.xy, rect, u0, u1))
            canvas.line(lerp(sa.xy, sc.xy, u0), lerp(sa.xy, sc.xy, u1), Vec3(0.55, 0.18, 0.18), 1);

        // 5) 按 C 在边上的比例核对纹理坐标：CB 段内逐点比较「UV 插值」与「世界坐标反算」
        double maxErr = 0.0;
        for (int k = 0; k <= 8; ++k) {
            double tk = hit.t + (1.0 - hit.t) * k / 8.0;
            Vec2 uvLerp = lerp(a.uv, b.uv, tk);
            Vec2 uvWorld = uvFromWorld(lerp(kA, kB, tk));
            maxErr = std::max(maxErr, std::max(std::fabs(uvLerp.x - uvWorld.x),
                                               std::fabs(uvLerp.y - uvWorld.y)));
        }
        info.uvMaxError = maxErr;
        os << "CB 段 9 个采样点的 UV 插值 / 世界反算 最大误差 = " << num(maxErr, 10)
           << "  => " << (maxErr < 1e-9 ? "纹理坐标连续，不发生跳变" : "纹理坐标不连续") << '\n';
        Vec3 texC = sampleChecker(hit.c.uv);
        os << "C 点纹理采样 (线性RGB) = " << fmt(texC) << '\n';
        if (rect.contains(sc.xy)) canvas.marker(sc.xy, colC, 5);
    } else {
        os << "A、B 同在近平面一侧：无裁剪交点 C，AB 全段保留。\n";
        double t0 = 0, t1 = 0;
        bool visible = liangBarsky(sa.xy, sb.xy, rect, t0, t1);
        info.windowVisible = visible; info.windowT0 = t0; info.windowT1 = t1;
        os << "AB 的二维窗口裁剪: Liang-Barsky " << (visible ? "可见" : "不可见")
           << " t=[" << num(t0) << ',' << num(t1) << "]\n";
        if (visible)
            canvas.line(lerp(sa.xy, sb.xy, t0), lerp(sa.xy, sb.xy, t1), colB, 3);
    }
    if (rect.contains(sa.xy)) canvas.marker(sa.xy, colA, 4);   // A 橙
    if (rect.contains(sb.xy)) canvas.marker(sb.xy, colB, 4);   // B 蓝
    info.report = os.str();
    return canvas;
}

void writeLog(const std::string& path, const std::string& content, bool append) {
    std::ofstream f(path, append ? std::ios::app : std::ios::trunc);
    f << content;
}

// ---------------------------------------------------------------------------
// 无窗口自测
// ---------------------------------------------------------------------------
int runSelfTest() {
    int fails = 0;
    auto check = [&fails](bool ok, const std::string& msg) {
        std::cout << (ok ? "  [OK]   " : "  [FAIL] ") << msg << '\n';
        if (!ok) ++fails;
    };
    std::cout << "Clip2D 自测（陈凯宁 · 二维裁剪）\n";

    ClipRect rect(0, 8, 0, 6);
    check((outCode(Vec2(-1, 3), rect) & CS_LEFT) != 0 &&
          (outCode(Vec2(9, 3), rect) & CS_RIGHT) != 0 &&
          (outCode(Vec2(4, -1), rect) & CS_BOTTOM) != 0 &&
          (outCode(Vec2(4, 7), rect) & CS_TOP) != 0 &&
          outCode(Vec2(4, 3), rect) == 0, "Cohen-Sutherland 区域码");

    Vec2 a(-10, 5), b(10, 5), c0, c1;
    double t0 = 0, t1 = 0;
    bool cs = cohenSutherland(a, b, rect, c0, c1, t0, t1);
    check(cs && std::fabs(t0 - 0.5) < 1e-9 && std::fabs(t1 - 0.9) < 1e-9 &&
          std::fabs(c0.x) < 1e-9 && std::fabs(c1.x - 8) < 1e-9,
          "Cohen-Sutherland 线段裁剪 t=[0.5,0.9] 端点=(0,5),(8,5)");
    double l0 = 0, l1 = 0;
    bool lb = liangBarsky(a, b, rect, l0, l1);
    check(lb && std::fabs(l0 - t0) < 1e-9 && std::fabs(l1 - t1) < 1e-9,
          "Liang-Barsky 与 Cohen-Sutherland 参数区间一致");
    double o0 = 0, o1 = 0;
    check(!liangBarsky(Vec2(-5, -5), Vec2(-1, -1), rect, o0, o1),
          "Liang-Barsky 完全在窗口外时拒绝");

    // Sutherland–Hodgman：三角形被窗口裁成四边形，UV 随插值
    std::vector<Vertex2> poly;
    auto mk = [](double x, double y, double u, double v) {
        Vertex2 p; p.xy = Vec2(x, y); p.uv = Vec2(u, v);
        p.world = Vec3(x, 0, y); p.w = 1.0; return p;
    };
    poly.push_back(mk(0, 0, 0, 0)); poly.push_back(mk(10, 0, 1, 0)); poly.push_back(mk(0, 10, 0, 1));
    ClipRect smallRect(0, 5, 0, 5);
    std::vector<Vertex2> clipped = sutherlandHodgman(poly, smallRect);
    bool uvOK = false;
    for (const Vertex2& p : clipped)
        if (std::fabs(p.xy.x - 5) < 1e-9 && std::fabs(p.xy.y - 5) < 1e-9 &&
            std::fabs(p.uv.x - 0.5) < 1e-9 && std::fabs(p.uv.y - 0.5) < 1e-9) uvOK = true;
    check(clipped.size() == 4 && uvOK, "Sutherland-Hodgman 多边形裁剪 + UV 属性插值");

    // 近平面裁剪：三角形 -> 4 顶点，交点 w=near 且 UV 线性插值
    std::vector<ViewVertex> vt;
    auto mkv = [](double w, double u, double v) {
        ViewVertex p; p.view = Vec3(0, 0, w); p.world = Vec3(u, 0, v); p.uv = Vec2(u, v); return p;
    };
    vt.push_back(mkv(-1, 0, 0)); vt.push_back(mkv(2, 1, 0)); vt.push_back(mkv(2, 0, 1));
    std::vector<ViewVertex> nv = clipNearPlane(vt, 0.1);
    bool nearOK = nv.size() == 4;
    for (const ViewVertex& p : nv) if (p.view.z < 0.1 - 1e-9) nearOK = false;
    check(nearOK, "近平面裁剪 w>=near：三角形裁成 4 顶点");
    Intersection ih = intersectNear(vt[0], vt[1], 0.1);
    check(std::fabs(ih.c.view.z - 0.1) < 1e-9 &&
          std::fabs(ih.c.uv.x - ih.t) < 1e-9,
          "交点 C 的 w 与 UV 按同一比例 t 插值");

    // 相机矩阵 / E 点机位核对
    Camera E = cameraE();
    check(std::fabs(length(E.f) - 1) < 1e-9 && std::fabs(length(E.r) - 1) < 1e-9 &&
          std::fabs(length(E.u) - 1) < 1e-9 && std::fabs(dot(E.f, E.r)) < 1e-9,
          "相机基 f/r/u 正交归一（与蒋征昂 Camera::setup 一致）");
    check(std::fabs(E.focal() - 0.5 * E.H / std::tan(45.0 * kPi / 360.0)) < 1e-9,
          "focal = 0.5*H/tan(fovY/2)");
    check(std::fabs(E.winY() - E.nearW * std::tan(45.0 * kPi / 360.0)) < 1e-9 &&
          std::fabs(E.winX() - E.winY() * E.aspect()) < 1e-9 &&
          std::fabs(E.winY() - E.nearW * 0.5 * E.H / E.focal()) < 1e-9 &&
          std::fabs(E.d() + E.nearW) < 1e-9,
          "gluPerspective / gi::CameraState 换算：d=-near, winY, winX");
    CameraState state = getCameraState(E);
    check(state.perspective && std::fabs(state.d - E.d()) < 1e-9 &&
          std::fabs(state.winX - E.winX()) < 1e-9 &&
          std::fabs(state.nearDist - E.nearW) < 1e-9 &&
          state.width == E.W && state.height == E.H &&
          state.viewportW == E.W && state.viewportH == E.H,
          "getCameraState() 与 gi::CameraState 字段一致（王语睿光追接口）");
    ViewVertex cv = E.toView(E.center, Vec2());
    Vertex2 cs2 = E.toScreen(cv);
    check(std::fabs(cs2.xy.x - 400) < 1e-6 && std::fabs(cs2.xy.y - 300) < 1e-6,
          "E 机位看向 center 投影到画面中心（与王语睿对齐）");

    // 实验一：E→F 推进后 A 跨近平面，C 的 UV 与纹理连续性
    double step = findAdvance(E);
    Camera F = cameraAt(E, step);
    ViewVertex fa = F.toView(kA, uvFromWorld(kA));
    ViewVertex fb = F.toView(kB, uvFromWorld(kB));
    check(step > 0 && fa.view.z < F.nearW && fb.view.z > F.nearW,
          "沿 E→F 推进后 A 在近平面后、B 在近平面前 (step=" + num(step, 2) + ")");
    Intersection hit = intersectNear(fa, fb, F.nearW);
    Vec2 uvLerp = lerp(fa.uv, fb.uv, hit.t);
    Vec2 uvWorld = uvFromWorld(hit.c.world);
    double err = std::max(std::fabs(uvLerp.x - uvWorld.x), std::fabs(uvLerp.y - uvWorld.y));
    check(hit.t > 0 && hit.t < 1 && std::fabs(hit.c.view.z - F.nearW) < 1e-9 && err < 1e-9,
          "C 在 AB 上，w=near，UV 插值与按边上比例反算一致");
    double maxErr = 0;
    for (int k = 0; k <= 8; ++k) {
        double tk = hit.t + (1 - hit.t) * k / 8.0;
        Vec2 p = lerp(fa.uv, fb.uv, tk), q = uvFromWorld(lerp(kA, kB, tk));
        maxErr = std::max(maxErr, std::max(std::fabs(p.x - q.x), std::fabs(p.y - q.y)));
    }
    check(maxErr < 1e-9, "保留段 CB 纹理坐标连续，不发生跳变");

    ClipRect screenRect(0, E.W, 0, E.H);
    FrameInfo info;
    Canvas before = renderFrame(E, screenRect, "E", 0.0, info);
    Canvas after = renderFrame(F, screenRect, "F", step, info);
    check(info.crossed && info.uvMaxError < 1e-9, "实验一整帧渲染含裁剪交点 C");
    check(before.saveBMP("Clip2D_E.bmp") && after.saveBMP("Clip2D_F.bmp"),
          "裁剪前后两张画面写入 BMP");

    std::cout << (fails == 0 ? "PASS\n" : "FAIL (" + std::to_string(fails) + " 项)\n");
    return fails == 0 ? 0 : 1;
}

void runExperiment(double step, bool interactive) {
    Camera E = cameraE();
    ClipRect rect(0, E.W, 0, E.H);
    const double autoStep = findAdvance(E);
    if (step < 0) step = autoStep;
    std::cout << "陈凯宁 · 二维裁剪 / 实验一：裁剪与观察\n"
              << "E 点机位 eye=(0.6,3.4,8.6)，沿 E→F 只平移相机，模型/纹理/灯位不变\n"
              << "自动推进距离=" << num(autoStep, 2) << "，本次使用=" << num(step, 2) << '\n';

    std::string log;
    log += "========== 陈凯宁 · 二维裁剪 / 实验一交点日志 ==========\n";
    log += "分工：负责模块「二维裁剪」，复用课程代码「二维裁剪」；"
           "与蒋征昂核对相机矩阵，与王语睿核对 E 点机位。\n";
    log += "算法：Cohen-Sutherland 线段裁剪、Liang-Barsky 参数化裁剪、"
           "Sutherland-Hodgman 多边形裁剪、近平面半空间裁剪（属性同步插值）。\n\n";
    FrameInfo info;
    Canvas before = renderFrame(E, rect, "E（推进前）", 0.0, info);
    log += info.report + '\n';
    Camera F = cameraAt(E, step);
    Canvas after = renderFrame(F, rect, "F（推进后）", step, info);
    log += info.report + '\n';
    log += "预计变化：A 端被裁去，保留 CB；CB 段纹理坐标按 C 在边上的比例线性插值，不发生跳变。\n";
    log += info.crossed ? ("验收：出现裁剪交点 C，UV 最大误差=" + num(info.uvMaxError, 10) + "，纹理连续。\n")
                        : "验收：本次推进距离未使 AB 跨过近平面，请用 --step 调整。\n";
    writeLog("Clip2D_log.txt", log, false);
    bool ok1 = before.saveBMP("Clip2D_E.bmp"), ok2 = after.saveBMP("Clip2D_F.bmp");
    std::cout << "已输出 Clip2D_E.bmp / Clip2D_F.bmp / Clip2D_log.txt "
              << (ok1 && ok2 ? "[画面写入成功]" : "[画面写入失败]") << '\n';
    std::cout << (info.crossed ? "出现裁剪交点 C，保留 CB，纹理连续。\n"
                               : "尚未跨过近平面，可用 --step 增大推进距离。\n");

#ifdef _WIN32
    if (interactive) {
        std::cout << "\n交互：w/s 推进或后退 0.25，r 一键返回 E，空格保存当前画面与日志，Esc 退出。\n";
        double cur = step;
        for (;;) {
            int ch = _getch();
            if (ch == 27) break;
            if (ch == 'r' || ch == 'R') cur = 0.0;
            else if (ch == 'w' || ch == 'W') cur += 0.25;
            else if (ch == 's' || ch == 'S') cur = std::max(0.0, cur - 0.25);
            else if (ch == ' ' || ch == 13) {
                Camera C = cameraAt(E, cur);
                FrameInfo fi;
                Canvas frame = renderFrame(C, rect, "交互机位", cur, fi);
                frame.saveBMP("Clip2D_interactive.bmp");
                writeLog("Clip2D_interactive_log.txt", fi.report + '\n', false);
                std::cout << "已保存当前画面与日志，step=" << num(cur, 2)
                          << (fi.crossed ? "，跨近平面，出现 C" : "，AB 未跨近平面") << '\n';
                continue;
            } else continue;
            Camera C = cameraAt(E, cur);
            ViewVertex a = C.toView(kA, uvFromWorld(kA));
            ViewVertex b = C.toView(kB, uvFromWorld(kB));
            std::cout << "step=" << num(cur, 2) << "  wA=" << num(a.view.z, 3)
                      << "  wB=" << num(b.view.z, 3) << "  near=" << C.nearW
                      << (((a.view.z - C.nearW) * (b.view.z - C.nearW) < 0) ? "  [AB 跨近平面]" : "")
                      << '\n';
        }
    }
#else
    (void)interactive;
#endif
}

} // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);   // 中文控制台输出与 /utf-8 一致
#endif
    bool test = false, interactive = false, noWindow = false, liveShot = false;
    double step = -1.0;
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        if (s == "--test") test = true;
        else if (s == "--interactive") interactive = true;
        else if (s == "--no-window") noWindow = true;
        else if (s == "--live-shot") liveShot = true;
        else if (s == "--step" && i + 1 < argc) step = std::atof(argv[++i]);
        else if (s == "--help" || s == "-h") {
            std::cout << "Clip2D.exe [--test] [--step N] [--no-window] [--live-shot] [--interactive]\n"
                      << "默认：打开 GLUT 实时窗口，CPU 管线每帧计算并实时显示裁剪结果\n";
            return 0;
        }
    }
    if (test) return runSelfTest();
    const double autoStep = findAdvance(cameraE());
    const double useStep = step < 0 ? autoStep : step;
    if (liveShot) return clip2dLiveShot(useStep);       // 无窗口验收：与实时窗口同一帧缓冲
    if (!noWindow) return clip2dLiveMain(argc, argv, useStep);
    runExperiment(step, interactive);
    return 0;
}

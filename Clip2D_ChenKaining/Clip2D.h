#pragma once
// =============================================================================
// 陈凯宁 · 二维裁剪模块（开题方案 03 小组分工：负责模块「二维裁剪」，复用课程代码「二维裁剪」）
//
// 独立 VS 工程，只读地沿用主代码的相机/投影约定，不修改既有源码：
//   * 与蒋征昂核对相机矩阵：tang/PBL_Lighting.cpp 的 Camera（f/r/u 基、focal、NEAR_W=0.1）
//   * 与王语睿核对 E 点机位：eye(0.6,3.4,8.6) center(0,1,0) up(0,1,0) fovY=45 800x600
//     并把 GI.cpp / gi::CameraState 需要的字段写入日志（d=-near、winX/winY、视口等）
//   * 实验一（PPT 第 3、8 页）：只移动相机沿 E→F 推进，地砖斜边 AB 跨过近平面，
//     A 端被裁去、保留 CB，按 C 在边上的比例核对 UV，保存裁剪前后画面与交点日志。
//
// 本文件只做二维/观察空间裁剪与属性插值，不依赖 OpenGL、不依赖任何第三方库。
// =============================================================================
#include <vector>
#include <string>
#include <cmath>
#include <cstddef>

namespace clip2d {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-9;

struct Vec2 {
    double x = 0.0, y = 0.0;
    Vec2() = default;
    Vec2(double xx, double yy) : x(xx), y(yy) {}
    Vec2 operator+(const Vec2& o) const { return Vec2(x + o.x, y + o.y); }
    Vec2 operator-(const Vec2& o) const { return Vec2(x - o.x, y - o.y); }
    Vec2 operator*(double s) const { return Vec2(x * s, y * s); }
};
inline Vec2 lerp(const Vec2& a, const Vec2& b, double t) { return a + (b - a) * t; }

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3() = default;
    Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}
    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
};
inline double dot(const Vec3& a, const Vec3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3  cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}
inline double length(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3   normalize(const Vec3& a) { double l = length(a); return l > kEps ? a * (1.0 / l) : Vec3(); }
inline Vec3   lerp(const Vec3& a, const Vec3& b, double t) { return a + (b - a) * t; }

// 二维裁剪窗口：x ∈ [left,right]，y ∈ [bottom,top]（与屏幕像素一致，y 向下）
struct ClipRect {
    double left = 0.0, right = 0.0, bottom = 0.0, top = 0.0;
    ClipRect() = default;
    ClipRect(double l, double r, double b, double t) : left(l), right(r), bottom(b), top(t) {}
    bool contains(const Vec2& p) const {
        return p.x >= left - kEps && p.x <= right + kEps &&
               p.y >= bottom - kEps && p.y <= top + kEps;
    }
};

// 带属性的二维顶点：裁剪坐标 xy + 世界坐标 + 纹理坐标 UV + 观察空间深度 w
// 所有裁剪都按同一参数 t 对全部属性做线性插值，保证裁剪后纹理连续、不跳变。
struct Vertex2 {
    Vec2 xy;
    Vec3 world;
    Vec2 uv;
    double w = 0.0;
};
inline Vertex2 lerpVertex(const Vertex2& a, const Vertex2& b, double t) {
    Vertex2 v;
    v.xy = lerp(a.xy, b.xy, t);
    v.world = lerp(a.world, b.world, t);
    v.uv = lerp(a.uv, b.uv, t);
    v.w = a.w + (b.w - a.w) * t;
    return v;
}

// 观察空间（透视除法之前）顶点：view = (xv, yv, w)，w 为沿相机前向的深度
struct ViewVertex {
    Vec3 view;
    Vec3 world;
    Vec2 uv;
};
inline ViewVertex lerpView(const ViewVertex& a, const ViewVertex& b, double t) {
    ViewVertex v;
    v.view = lerp(a.view, b.view, t);
    v.world = lerp(a.world, b.world, t);
    v.uv = lerp(a.uv, b.uv, t);
    return v;
}

// 相机：字段与 tang/PBL_Lighting.cpp 的 Camera 一致，另存 GI 光追需要的换算结果
struct Camera {
    Vec3 eye{ 0.6, 3.4, 8.6 };       // E 点机位
    Vec3 center{ 0.0, 1.0, 0.0 };
    Vec3 up{ 0.0, 1.0, 0.0 };
    double fovYDeg = 45.0;
    int W = 800, H = 600;
    double nearW = 0.1;              // NEAR_W：观察空间 w 下限（近平面）
    double farW = 1000.0;
    Vec3 f, r, u;                    // 前 / 右 / 上 三个单位基向量

    void setup() {
        f = normalize(center - eye);
        r = normalize(cross(f, up));
        u = cross(r, f);
    }
    double aspect() const { return double(W) / double(H); }
    double focal() const { return 0.5 * H / std::tan(fovYDeg * kPi / 360.0); }
    double d() const { return -nearW; }                              // gi::CameraState::d
    double winY() const { return nearW * std::tan(fovYDeg * kPi / 360.0); } // 投影窗口半高
    double winX() const { return winY() * aspect(); }               // 投影窗口半宽

    ViewVertex toView(const Vec3& p, const Vec2& uv) const {
        Vec3 d3 = p - eye;
        ViewVertex v;
        v.view = Vec3(dot(d3, r), dot(d3, u), dot(d3, f));
        v.world = p;
        v.uv = uv;
        return v;
    }
    // 观察空间 -> 屏幕像素（x 向右、y 向下，第 0 行在顶部）
    Vertex2 toScreen(const ViewVertex& v) const {
        Vertex2 s;
        double w = v.view.z;
        s.xy = Vec2(0.5 * W + v.view.x * focal() / w,
                    0.5 * H - v.view.y * focal() / w);
        s.world = v.world;
        s.uv = v.uv;
        s.w = w;
        return s;
    }
    std::string cameraStateLog(const std::string& tag) const;
};

// 陈凯宁在《CPU光追接口需求》中要提供的 getCameraState()：
// 纯数据结构，字段名/类型与 GI.cpp 的 gi::CameraState 完全一致，不依赖 GI.cpp，
// 接入层可逐字段拷贝给光追模块（避免在多个 .cpp 里重复包含 GI.cpp）。
struct CameraState {
    Vec3 eye{ 0, 1, 10 }, center{ 0, 0, 0 }, up{ 0, 1, 0 };
    bool perspective = true;
    double d = -2, winX = 4, winY = 3;
    double nearDist = 2, farDist = 1000;
    int width = 800, height = 600;
    int viewportX = 0, viewportY = 0, viewportW = 0, viewportH = 0;
};
CameraState getCameraState(const Camera& cam);

// ------------------------------ 裁剪算法 -----------------------------------
enum : unsigned { CS_LEFT = 1u, CS_RIGHT = 2u, CS_BOTTOM = 4u, CS_TOP = 8u };

// Cohen–Sutherland 区域码
unsigned outCode(const Vec2& p, const ClipRect& rect);

// Cohen–Sutherland 线段裁剪；返回是否保留，ca/cb 为裁剪后端点，
// t0/t1 为相对原始线段 A→B 的参数区间（用于求交点 C 的比例、插值 UV）。
bool cohenSutherland(const Vec2& a, const Vec2& b, const ClipRect& rect,
                     Vec2& ca, Vec2& cb, double& t0, double& t1);

// Liang–Barsky 参数化线段裁剪；t0/t1 同上
bool liangBarsky(const Vec2& a, const Vec2& b, const ClipRect& rect,
                 double& t0, double& t1);

// Sutherland–Hodgman 凸多边形裁剪（对矩形窗口四条边逐次裁剪），属性同步插值
std::vector<Vertex2> sutherlandHodgman(const std::vector<Vertex2>& poly, const ClipRect& rect);

// 近平面裁剪：w >= nearW 的半空间（三角形 -> 3 或 4 个顶点），属性同步插值
std::vector<ViewVertex> clipNearPlane(const std::vector<ViewVertex>& poly, double nearW);

// 组合管线：观察空间三角形 -> 近平面裁剪 -> 屏幕二维窗口裁剪 -> 凸多边形
std::vector<Vertex2> clipTriangle(const Camera& cam, const ViewVertex* tri, const ClipRect& rect);

// 近平面与线段 AB 的交点（实验一的 C 点），t 为 A→B 的比例
struct Intersection {
    double t = 0.0;
    ViewVertex c;
};
Intersection intersectNear(const ViewVertex& a, const ViewVertex& b, double nearW);

// ------------------------------ 画面输出 -----------------------------------
// 8×N 格纹：UV 已按 uvScale=4 归一化到 [0,4]，用于检查裁剪前后纹理是否连续
Vec3 sampleChecker(const Vec2& uv);
unsigned char linearToByte(double c);

struct Canvas {
    int w = 0, h = 0;
    std::vector<unsigned char> rgb;
    std::vector<double> depth;
    Canvas(int ww, int hh, const Vec3& bg);
    void set(int x, int y, const Vec3& color);
    void line(Vec2 a, Vec2 b, const Vec3& color, int thickness = 1);
    void marker(Vec2 p, const Vec3& color, int size = 4);
    // 透视校正 UV 插值（uv/w、1/w 重心插值）+ w 深度缓冲
    void fillTri(const Vertex2& a, const Vertex2& b, const Vertex2& c);
    bool saveBMP(const std::string& path) const;
};

// 把任意 CPU 帧缓冲（RGB8，行 0 在顶部）写成 24 位 BMP，供实时窗口一键保存
bool writeBMP(const std::string& path, const unsigned char* rgb, int w, int h);

} // namespace clip2d

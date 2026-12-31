#include "Clip2D.h"
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace clip2d {

// ---------------------------------------------------------------------------
// 相机状态：与 GI.cpp 的 gi::CameraState / CPU光追接口使用说明.md 对齐
// ---------------------------------------------------------------------------
std::string Camera::cameraStateLog(const std::string& tag) const {
    std::ostringstream os;
    os << std::fixed << std::setprecision(6);
    auto v3 = [&os](const char* n, const Vec3& v) {
        os << n << "=(" << v.x << ',' << v.y << ',' << v.z << ") ";
    };
    os << "[" << tag << "] 相机状态 / gi::CameraState 对齐字段\n";
    v3("eye", eye); v3("center", center); v3("up", up); os << '\n';
    v3("f(前)", f); v3("r(右)", r); v3("u(上)", u); os << '\n';
    os << "perspective=true  d=" << d() << "  winX=" << winX() << "  winY=" << winY() << '\n';
    os << "nearDist=" << nearW << "  farDist=" << farW
       << "  width=" << W << "  height=" << H
       << "  aspect=" << aspect() << "  fovYDeg=" << fovYDeg
       << "  focal=" << focal() << '\n';
    os << "viewportX=0  viewportY=0  viewportW=" << W << "  viewportH=" << H
       << "  (左上角原点；GL 左下角换算 viewportY=height-glY-viewportH=0)\n";
    // 蒋征昂相机矩阵核对：gluPerspective 等价换算
    os << "矩阵核对 gluPerspective: d=-near=" << -nearW
       << "  winY=near*tan(fovY/2)=" << nearW * std::tan(fovYDeg * kPi / 360.0)
       << "  winX=winY*aspect=" << winX()
       << "  focal=0.5*H/tan(fovY/2)=" << focal()
       << "  near*0.5*H/focal=" << nearW * 0.5 * H / focal() << '\n';
    CameraState s = getCameraState(*this);
    os << "getCameraState(): perspective=" << (s.perspective ? "true" : "false")
       << " d=" << s.d << " winX=" << s.winX << " winY=" << s.winY
       << " nearDist=" << s.nearDist << " farDist=" << s.farDist
       << " width=" << s.width << " height=" << s.height
       << " viewport=(" << s.viewportX << ',' << s.viewportY << ','
       << s.viewportW << ',' << s.viewportH << ")\n";
    return os.str();
}

CameraState getCameraState(const Camera& cam) {
    CameraState s;
    s.eye = cam.eye; s.center = cam.center; s.up = cam.up;
    s.perspective = true;
    s.d = cam.d(); s.winX = cam.winX(); s.winY = cam.winY();
    s.nearDist = cam.nearW; s.farDist = cam.farW;
    s.width = cam.W; s.height = cam.H;
    s.viewportX = 0; s.viewportY = 0; s.viewportW = cam.W; s.viewportH = cam.H;
    return s;
}

// ---------------------------------------------------------------------------
// Cohen–Sutherland 线段裁剪
// ---------------------------------------------------------------------------
unsigned outCode(const Vec2& p, const ClipRect& rect) {
    unsigned c = 0;
    if (p.x < rect.left)  c |= CS_LEFT;
    if (p.x > rect.right) c |= CS_RIGHT;
    if (p.y < rect.bottom) c |= CS_BOTTOM;
    if (p.y > rect.top)   c |= CS_TOP;
    return c;
}

static double segmentParam(const Vec2& a, const Vec2& b, const Vec2& p) {
    double dx = b.x - a.x, dy = b.y - a.y;
    if (std::fabs(dx) >= std::fabs(dy)) {
        return std::fabs(dx) > kEps ? (p.x - a.x) / dx : 0.0;
    }
    return (p.y - a.y) / dy;
}

bool cohenSutherland(const Vec2& a, const Vec2& b, const ClipRect& rect,
                     Vec2& ca, Vec2& cb, double& t0, double& t1) {
    Vec2 p0 = a, p1 = b;
    unsigned c0 = outCode(p0, rect), c1 = outCode(p1, rect);
    for (int it = 0; it < 16 && (c0 | c1) != 0; ++it) {
        if ((c0 & c1) != 0) { t0 = t1 = 0.0; return false; }       // 同在窗口外侧
        unsigned out = c0 ? c0 : c1;
        double x = 0.0, y = 0.0;
        double dx = p1.x - p0.x, dy = p1.y - p0.y;
        if (out & CS_LEFT)       { x = rect.left;  y = p0.y + dy * (rect.left  - p0.x) / dx; }
        else if (out & CS_RIGHT) { x = rect.right; y = p0.y + dy * (rect.right - p0.x) / dx; }
        else if (out & CS_BOTTOM){ y = rect.bottom;x = p0.x + dx * (rect.bottom- p0.y) / dy; }
        else if (out & CS_TOP)   { y = rect.top;   x = p0.x + dx * (rect.top  - p0.y) / dy; }
        Vec2 q(x, y);
        if (out == c0) { p0 = q; c0 = outCode(p0, rect); }
        else           { p1 = q; c1 = outCode(p1, rect); }
    }
    if ((c0 | c1) != 0) { t0 = t1 = 0.0; return false; }
    ca = p0; cb = p1;
    t0 = segmentParam(a, b, ca);
    t1 = segmentParam(a, b, cb);
    if (t0 > t1) { std::swap(t0, t1); std::swap(ca, cb); }
    t0 = std::max(0.0, std::min(1.0, t0));
    t1 = std::max(0.0, std::min(1.0, t1));
    return true;
}

// ---------------------------------------------------------------------------
// Liang–Barsky 参数化线段裁剪
// ---------------------------------------------------------------------------
bool liangBarsky(const Vec2& a, const Vec2& b, const ClipRect& rect,
                 double& t0, double& t1) {
    double dx = b.x - a.x, dy = b.y - a.y;
    double p[4] = { -dx, dx, -dy, dy };
    double q[4] = { a.x - rect.left, rect.right - a.x,
                    a.y - rect.bottom, rect.top - a.y };
    t0 = 0.0; t1 = 1.0;
    for (int i = 0; i < 4; ++i) {
        if (std::fabs(p[i]) < kEps) {
            if (q[i] < 0.0) return false;                 // 平行且在窗口外
        } else {
            double r = q[i] / p[i];
            if (p[i] < 0.0) t0 = std::max(t0, r);         // 进入窗口
            else            t1 = std::min(t1, r);         // 离开窗口
            if (t0 > t1) return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Sutherland–Hodgman 多边形裁剪（矩形窗口四条半空间，属性同步插值）
// ---------------------------------------------------------------------------
std::vector<Vertex2> sutherlandHodgman(const std::vector<Vertex2>& poly, const ClipRect& rect) {
    std::vector<Vertex2> cur = poly;
    for (int edge = 0; edge < 4 && cur.size() >= 3; ++edge) {
        // 边顺序：x>=left, x<=right, y>=bottom, y<=top
        auto coord = [edge](const Vertex2& v) -> double {
            return edge < 2 ? v.xy.x : v.xy.y;
        };
        double bound = (edge == 0) ? rect.left :
                       (edge == 1) ? rect.right :
                       (edge == 2) ? rect.bottom : rect.top;
        bool lower = (edge == 0) || (edge == 2);   // lower: coord >= bound
        auto inside = [&](const Vertex2& v) {
            return lower ? coord(v) >= bound - kEps : coord(v) <= bound + kEps;
        };
        auto crossAt = [&](const Vertex2& a, const Vertex2& b) {
            double denom = coord(b) - coord(a);
            double t = std::fabs(denom) > kEps ? (bound - coord(a)) / denom : 0.0;
            return lerpVertex(a, b, t);
        };
        std::vector<Vertex2> next;
        const size_t n = cur.size();
        for (size_t i = 0; i < n; ++i) {
            const Vertex2& a = cur[i];
            const Vertex2& b = cur[(i + 1) % n];
            bool ina = inside(a), inb = inside(b);
            if (ina) next.push_back(a);
            if (ina != inb) next.push_back(crossAt(a, b));
        }
        cur.swap(next);
        // 顶点恰好落在边界上时会产生重复交点，去重以免后续裁剪/三角化出现退化三角形
        std::vector<Vertex2> clean;
        for (const Vertex2& v : cur) {
            if (clean.empty() ||
                std::fabs(v.xy.x - clean.back().xy.x) > kEps ||
                std::fabs(v.xy.y - clean.back().xy.y) > kEps) clean.push_back(v);
        }
        if (clean.size() > 1 &&
            std::fabs(clean.front().xy.x - clean.back().xy.x) <= kEps &&
            std::fabs(clean.front().xy.y - clean.back().xy.y) <= kEps) clean.pop_back();
        cur.swap(clean);
    }
    if (cur.size() < 3) cur.clear();
    return cur;
}

// ---------------------------------------------------------------------------
// 近平面裁剪：w >= nearW（等价于 tang/PBL_Lighting.cpp 的 clipNear）
// ---------------------------------------------------------------------------
std::vector<ViewVertex> clipNearPlane(const std::vector<ViewVertex>& poly, double nearW) {
    std::vector<ViewVertex> out;
    const size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        const ViewVertex& a = poly[i];
        const ViewVertex& b = poly[(i + 1) % n];
        bool ina = a.view.z >= nearW, inb = b.view.z >= nearW;
        if (ina) out.push_back(a);
        if (ina != inb) {
            double t = (nearW - a.view.z) / (b.view.z - a.view.z);
            out.push_back(lerpView(a, b, t));
        }
    }
    if (out.size() < 3) out.clear();
    return out;
}

std::vector<Vertex2> clipTriangle(const Camera& cam, const ViewVertex* tri,
                                  const ClipRect& rect) {
    std::vector<ViewVertex> view(tri, tri + 3);
    std::vector<ViewVertex> near = clipNearPlane(view, cam.nearW);
    std::vector<Vertex2> screen;
    screen.reserve(near.size());
    for (const ViewVertex& v : near) screen.push_back(cam.toScreen(v));
    return sutherlandHodgman(screen, rect);
}

Intersection intersectNear(const ViewVertex& a, const ViewVertex& b, double nearW) {
    Intersection hit;
    hit.t = (nearW - a.view.z) / (b.view.z - a.view.z);
    hit.c = lerpView(a, b, hit.t);
    return hit;
}

// ---------------------------------------------------------------------------
// 画面输出
// ---------------------------------------------------------------------------
Vec3 sampleChecker(const Vec2& uv) {
    const double gu = uv.x - std::floor(uv.x);
    const double gv = uv.y - std::floor(uv.y);
    const double grout = 0.025;
    if (gu < grout || gu > 1.0 - grout || gv < grout || gv > 1.0 - grout)
        return Vec3(0.08, 0.08, 0.09);                 // 砖缝
    int iu = int(std::floor(uv.x)), iv = int(std::floor(uv.y));
    int parity = ((iu + iv) % 2 + 2) % 2;
    return parity == 0 ? Vec3(0.80, 0.80, 0.76) : Vec3(0.30, 0.33, 0.36);
}

unsigned char linearToByte(double c) {
    c = std::max(0.0, std::min(1.0, c));
    double s = c <= 0.0031308 ? 12.92 * c : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
    return (unsigned char)(std::max(0.0, std::min(1.0, s)) * 255.0 + 0.5);
}

Canvas::Canvas(int ww, int hh, const Vec3& bg)
    : w(ww), h(hh), rgb(size_t(ww) * size_t(hh) * 3), depth(size_t(ww) * size_t(hh), 1e30) {
    unsigned char r = linearToByte(bg.x), g = linearToByte(bg.y), b = linearToByte(bg.z);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            size_t i = (size_t(y) * w + x) * 3;
            rgb[i] = r; rgb[i + 1] = g; rgb[i + 2] = b;
        }
}

void Canvas::set(int x, int y, const Vec3& color) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    size_t i = (size_t(y) * w + x) * 3;
    rgb[i] = linearToByte(color.x);
    rgb[i + 1] = linearToByte(color.y);
    rgb[i + 2] = linearToByte(color.z);
}

void Canvas::line(Vec2 a, Vec2 b, const Vec3& color, int thickness) {
    double dx = b.x - a.x, dy = b.y - a.y;
    int steps = int(std::max(std::fabs(dx), std::fabs(dy))) + 1;
    if (steps > 100000) steps = 100000;
    for (int i = 0; i <= steps; ++i) {
        double t = double(i) / double(steps);
        Vec2 p = lerp(a, b, t);
        int px = int(std::lround(p.x)), py = int(std::lround(p.y));
        for (int oy = -thickness / 2; oy <= thickness / 2; ++oy)
            for (int ox = -thickness / 2; ox <= thickness / 2; ++ox)
                set(px + ox, py + oy, color);
    }
}

void Canvas::marker(Vec2 p, const Vec3& color, int size) {
    int px = int(std::lround(p.x)), py = int(std::lround(p.y));
    for (int y = -size; y <= size; ++y)
        for (int x = -size; x <= size; ++x)
            set(px + x, py + y, color);
}

void Canvas::fillTri(const Vertex2& a, const Vertex2& b, const Vertex2& c) {
    double minx = std::min(a.xy.x, std::min(b.xy.x, c.xy.x));
    double maxx = std::max(a.xy.x, std::max(b.xy.x, c.xy.x));
    double miny = std::min(a.xy.y, std::min(b.xy.y, c.xy.y));
    double maxy = std::max(a.xy.y, std::max(b.xy.y, c.xy.y));
    int x0 = std::max(0, int(std::floor(minx))), x1 = std::min(w - 1, int(std::ceil(maxx)));
    int y0 = std::max(0, int(std::floor(miny))), y1 = std::min(h - 1, int(std::ceil(maxy)));
    double d = (b.xy.y - c.xy.y) * (a.xy.x - c.xy.x) + (c.xy.x - b.xy.x) * (a.xy.y - c.xy.y);
    if (std::fabs(d) < 1e-12) return;
    double invd = 1.0 / d;
    for (int y = y0; y <= y1; ++y) {
        double py = y + 0.5;
        for (int x = x0; x <= x1; ++x) {
            double px = x + 0.5;
            double l0 = ((b.xy.y - c.xy.y) * (px - c.xy.x) + (c.xy.x - b.xy.x) * (py - c.xy.y)) * invd;
            double l1 = ((c.xy.y - a.xy.y) * (px - c.xy.x) + (a.xy.x - c.xy.x) * (py - c.xy.y)) * invd;
            double l2 = 1.0 - l0 - l1;
            if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) continue;
            double invW = l0 / a.w + l1 / b.w + l2 / c.w;
            if (invW <= 1e-12) continue;
            double depthW = 1.0 / invW;
            size_t idx = size_t(y) * w + x;
            if (depthW >= depth[idx]) continue;
            // 透视校正：重心插值 uv/w 与 1/w，再相除还原 UV
            Vec2 uvw(l0 * a.uv.x / a.w + l1 * b.uv.x / b.w + l2 * c.uv.x / c.w,
                       l0 * a.uv.y / a.w + l1 * b.uv.y / b.w + l2 * c.uv.y / c.w);
            Vec2 uv(uvw.x * depthW, uvw.y * depthW);
            depth[idx] = depthW;
            set(x, y, sampleChecker(uv));
        }
    }
}

bool Canvas::saveBMP(const std::string& path) const {
    return writeBMP(path, rgb.data(), w, h);
}

bool writeBMP(const std::string& path, const unsigned char* src, int w, int h) {
    if (!src || w <= 0 || h <= 0) return false;
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    auto put16 = [&f](unsigned v) { f.put(char(v & 0xFF)); f.put(char((v >> 8) & 0xFF)); };
    auto put32 = [&f](unsigned long v) {
        for (int i = 0; i < 4; ++i) f.put(char((v >> (8 * i)) & 0xFF));
    };
    const int rowBytes = ((w * 3 + 3) / 4) * 4;
    const unsigned long dataSize = (unsigned long)rowBytes * h;
    f.put('B'); f.put('M');
    put32(14 + 40 + dataSize);
    put16(0); put16(0);
    put32(14 + 40);
    put32(40);                 // BITMAPINFOHEADER
    put32((unsigned long)w);
    put32((unsigned long)h);
    put16(1); put16(24);
    put32(0); put32(dataSize); put32(0); put32(0); put32(0); put32(0);
    std::vector<char> row(rowBytes, 0);
    for (int y = 0; y < h; ++y) {
        int srcY = h - 1 - y;                     // BMP 自下而上
        std::fill(row.begin(), row.end(), char(0));
        for (int x = 0; x < w; ++x) {
            size_t i = (size_t(srcY) * w + x) * 3;
            row[x * 3] = char(src[i + 2]);
            row[x * 3 + 1] = char(src[i + 1]);
            row[x * 3 + 2] = char(src[i]);
        }
        f.write(row.data(), rowBytes);
    }
    return bool(f);
}

} // namespace clip2d

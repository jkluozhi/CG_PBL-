/*==============================================================================
  实验二_光照与阴影.cpp  ——  PBL 迷你三维展厅 · 唐政宇负责部分（精简版）
  ------------------------------------------------------------------------------
  内容（对应任务书「交互式光照」与 PPT 对照实验二「相机与灯光可见性」）：
    1) 自编 CPU 管线：透视投影、近平面裁剪、三角形光栅化、相机深度缓冲（zbuf）；
    2) Phong 局部光照：环境 + Lambert 漫反射 + Phong 高光，Flat / Gouraud / Phong 三种着色；
       光源：主光 L0（顶灯）、第二可移动点光源 L1、天花板面光源（矩形 N×N 采样）；
    3) 纹理采样：双线性 + sRGB 逆传递码；地球仪贴图 earth.bmp、承影面贴图 checker.bmp；
    4) 阴影：从点光源出发的透视阴影图（光源深度缓冲）+ 2x2 PCF，三种着色都参与阴影；
    5) 实验二：固定机位/灯/承影面，只移动挡板，使承影面上同一表面点 S 进出阴影；
       按 l 打印 S 的相机深度、UV/纹理采样、光源空间深度 zL、阴影图深度 zS 与判定结果。
  OpenGL 只用于窗口、二维显示（GL_POINTS）和 HUD 文字，三维计算全部在 CPU 上完成。

  三个"代码接口"（文件里按 ★ 标出，可单独拿去用）：
    ★ 接口 1  Phong 光照   : shadePhong()
    ★ 接口 2  纹理采样     : Texture::sample()
    ★ 接口 3  深度缓冲     : DepthBuffer（testAndSet / at），相机 zbuf 与光源深度图共用
==============================================================================*/
#ifndef _CRT_SECURE_NO_WARNINGS
#  define _CRT_SECURE_NO_WARNINGS
#endif
#ifndef NOMINMAX
#  define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define GLUT_DISABLE_ATEXIT_HACK
#include "GLUT.H"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <vector>
#include <algorithm>

#ifndef M_PI
#  define M_PI 3.14159265358979323846
#endif

/*==============================================================================
  0. 向量与颜色工具（线性 RGB 一律用 Vec3）
==============================================================================*/
struct Vec2 {
    double u, v;
    Vec2() : u(0), v(0) {}
    Vec2(double a, double b) : u(a), v(b) {}
};

struct Vec3 {
    double x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
};
static inline Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 operator*(const Vec3& a, double s) { return Vec3(a.x * s, a.y * s, a.z * s); }
static inline Vec3 operator*(const Vec3& a, const Vec3& b) { return Vec3(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline double vlen(const Vec3& a) { return sqrt(dot(a, a)); }
static inline Vec3 vnorm(const Vec3& a) {
    double l = vlen(a);
    return l > 1e-12 ? a * (1.0 / l) : Vec3(0, 0, 0);
}

static inline double srgbToLinear(double c) {
    if (c <= 0.0) return 0.0;
    if (c >= 1.0) return 1.0;
    return (c <= 0.04045) ? (c / 12.92) : pow((c + 0.055) / 1.055, 2.4);
}
static inline double linearToSrgb(double c) {
    if (c <= 0.0) return 0.0;
    if (c >= 1.0) return 1.0;
    return (c <= 0.0031308) ? (c * 12.92) : (1.055 * pow(c, 1.0 / 2.4) - 0.055);
}
/* 线性 RGB -> 0..255（sRGB 编码 + clamp） */
static inline void rgbToByte(const Vec3& c, unsigned char out[3]) {
    double ch[3] = { linearToSrgb(c.x), linearToSrgb(c.y), linearToSrgb(c.z) };
    for (int i = 0; i < 3; ++i) {
        if (ch[i] < 0) ch[i] = 0;
        if (ch[i] > 1) ch[i] = 1;
        out[i] = (unsigned char)(ch[i] * 255.0 + 0.5);
    }
}

/*==============================================================================
  ★ 接口 2：纹理采样（BMP 读取与采样全部自写，不依赖第三方图片库）
  ------------------------------------------------------------------------------
  · rgb 为已解码的 RGB8，顶行在上（sRGB）；
  · load(path) 读 24 位未压缩 BMP：14 字节文件头 + 40 字节信息头（BITMAPINFOHEADER），
    像素按 BGR 存、默认底行在前（height>0 时倒序读；height<0 为顶行在前），
    每行字节数补到 4 的倍数（padding）；
  · sample(u, v)：u、v 自动平铺到 [0,1]，v=0 是图片底行；
    双线性过滤在"线性 RGB"里做（先把 4 个 texel 做 sRGB 逆传递码再插值），
    返回线性 RGB；无纹理时调用方用 Kd。
==============================================================================*/
struct Texture {
    int w, h;
    std::vector<unsigned char> rgb;
    Texture() : w(0), h(0) {}
    bool load(const char* path) {
        FILE* f = fopen(path, "rb");
        if (!f) return false;
        unsigned char fh[14], ih[40];
        if (fread(fh, 1, 14, f) != 14 || fread(ih, 1, 40, f) != 40) { fclose(f); return false; }
        if (fh[0] != 'B' || fh[1] != 'M') { fclose(f); return false; }
        int dataOff = (int)(fh[10] | (fh[11] << 8) | (fh[12] << 16) | (fh[13] << 24));
        int ww = (int)(ih[4] | (ih[5] << 8) | (ih[6] << 16) | (ih[7] << 24));
        int hh = (int)(ih[8] | (ih[9] << 8) | (ih[10] << 16) | (ih[11] << 24));
        int bpp = (int)(ih[14] | (ih[15] << 8));
        int comp = (int)(ih[16] | (ih[17] << 8) | (ih[18] << 16) | (ih[19] << 24));
        if (ww <= 0 || hh == 0 || bpp != 24 || comp != 0) { fclose(f); return false; }
        bool topDown = (hh < 0);
        if (hh < 0) hh = -hh;
        int rowBytes = ww * 3;
        int pad = (4 - rowBytes % 4) % 4;
        std::vector<unsigned char> raw((size_t)(rowBytes + pad) * hh);
        fseek(f, (long)dataOff, SEEK_SET);
        if (fread(raw.data(), 1, raw.size(), f) != raw.size()) { fclose(f); return false; }
        fclose(f);
        w = ww; h = hh;
        rgb.assign((size_t)w * h * 3, 0);
        for (int y = 0; y < h; ++y) {
            int sy = topDown ? y : (h - 1 - y);     /* BMP 底行在前 -> 翻成顶行在上 */
            const unsigned char* src = &raw[(size_t)sy * (rowBytes + pad)];
            unsigned char* dst = &rgb[(size_t)y * w * 3];
            for (int x = 0; x < w; ++x) {
                dst[x * 3 + 0] = src[x * 3 + 2];    /* BGR -> RGB */
                dst[x * 3 + 1] = src[x * 3 + 1];
                dst[x * 3 + 2] = src[x * 3 + 0];
            }
        }
        return true;
    }
    bool ok() const { return w > 0 && h > 0 && !rgb.empty(); }
    Vec3 sample(double u, double v) const {
        if (!ok()) return Vec3(1, 1, 1);
        u -= floor(u); v -= floor(v);
        double x = u * w - 0.5;
        double y = (1.0 - v) * h - 0.5;            /* 顶行在上 → 行号从顶往下 */
        int x0 = (int)floor(x), y0 = (int)floor(y);
        double fx = x - x0, fy = y - y0;
        Vec3 acc(0, 0, 0);
        for (int j = 0; j < 2; ++j) {
            int ty = y0 + j;
            if (ty < 0) ty = 0;
            if (ty > h - 1) ty = h - 1;
            for (int i = 0; i < 2; ++i) {
                int tx = ((x0 + i) % w + w) % w;   /* 横向平铺 */
                const unsigned char* c = &rgb[((size_t)ty * w + tx) * 3];
                double wgt = (i ? fx : 1.0 - fx) * (j ? fy : 1.0 - fy);
                acc.x += wgt * srgbToLinear(c[0] / 255.0);
                acc.y += wgt * srgbToLinear(c[1] / 255.0);
                acc.z += wgt * srgbToLinear(c[2] / 255.0);
            }
        }
        return acc;
    }
};

/*==============================================================================
  ★ 接口 3：深度缓冲（相机 zbuf 与光源深度图共用同一个类型）
  ------------------------------------------------------------------------------
  存"沿视线/光轴的距离 w"（正数，越小越近）；+1e30 表示没有几何。
    init(w,h) / clear()      初始化 / 清空
    testAndSet(x, y, w)      深度测试：更近则写入并返回 true（消隐就靠它）
    at(x, y)                 读深度（阴影比较、深度图显示、实验二记录）
==============================================================================*/
struct DepthBuffer {
    int W, H;
    std::vector<float> z;
    DepthBuffer() : W(0), H(0) {}
    void init(int w, int h) { W = w; H = h; z.assign((size_t)w * h, 1e30f); }
    void clear() { std::fill(z.begin(), z.end(), 1e30f); }
    inline bool testAndSet(int x, int y, double w) {
        if (x < 0 || y < 0 || x >= W || y >= H) return false;
        float& d = z[(size_t)y * W + x];
        if (w < (double)d) { d = (float)w; return true; }
        return false;
    }
    inline double at(int x, int y) const {
        if (x < 0 || y < 0 || x >= W || y >= H) return 1e30;
        return (double)z[(size_t)y * W + x];
    }
};

/*==============================================================================
  材质 / 灯光 / 光源相机参数
==============================================================================*/
struct Material {
    Vec3   Kd;           /* 漫反射系数（贴图网格取中性灰，纹理只调制漫反射项） */
    Vec3   Ks;           /* 镜面系数 */
    double shin;         /* 高光指数 */
    int    texId;        /* -1 纯色；0 棋盘；1 地球仪 */
    double uvScale;      /* UV 平铺次数 */
    Material() : Kd(0.8, 0.8, 0.8), Ks(0.2, 0.2, 0.2), shin(16), texId(-1), uvScale(1.0) {}
};

/* 点光源（L0 顶灯、L1 可移动点光源）：位置、光色、衰减、开关；az/h/r 给 q/w/a/d 移动用 */
struct Light {
    Vec3   pos;          /* 点光源世界坐标（可移动） */
    Vec3   color;        /* 线性 RGB = 光色 × 强度 */
    double kc, kl, kq;   /* 距离衰减分母 kc + kl*r + kq*r*r */
    bool   enabled;      /* 是否参与着色 */
    double az, h, r;     /* 移动参数：方位角（度）/ 高度 / 到世界 Y 轴的水平距离 */
    int    colorIdx;     /* 光色编号（e 键循环用） */
    Light() : pos(-3.2, 5.6, 3.4), color(1.0, 0.96, 0.90), kc(1), kl(0), kq(0),
              enabled(true), az(-43.3), h(5.6), r(4.67), colorIdx(0) {}
};

/* 天花板面光源：矩形面板，水平贴在 y = pos.y；用 N×N 个等权采样点近似 */
struct AreaLight {
    Vec3   pos;          /* 面板中心世界坐标 */
    double halfX, halfZ; /* 沿世界 X / Z 的半宽、半深 */
    Vec3   color;        /* 线性 RGB 光色（已含亮度） */
    int    N;            /* 每边采样数（1..5），总样本 N*N */
    bool   enabled;
    AreaLight() : pos(0.0, 4.6, 0.6), halfX(1.6), halfZ(0.9),
                  color(0.36, 0.35, 0.32), N(3), enabled(true) {}
};

/*==============================================================================
  ★ 接口 1：Phong 光照（一个点光源的贡献；多光源求和见 shadeSurface）
  ------------------------------------------------------------------------------
  输入：P 世界坐标、N 单位法向、V 指向视点的单位向量、
        KdEff 漫反射系数（纯色 Kd，或 Kd ⊙ 纹理采样值，线性 RGB）、
        Ks 镜面系数、shin 高光指数、L 一个点光源、shadowed 是否被该光源遮挡。
  输出：该光源的线性 RGB 贡献（不含环境项）：
        KdEff ⊙ color · max(N·L,0) · atten + Ks ⊙ color · max(R·V,0)^shin · atten
        atten = 1 / (kc + kl*r + kq*r²)，r = |L.pos − P|
        shadowed = true 时该光源贡献为 0（漫反射与高光被挡掉）。
  Flat / Gouraud / Phong 三种着色只是"在哪里调用 shadeSurface"不同。
==============================================================================*/
static Vec3 shadePhong(const Vec3& P, const Vec3& N, const Vec3& V,
                       const Vec3& KdEff, const Vec3& Ks, double shin,
                       const Light& L, bool shadowed)
{
    Vec3 c(0, 0, 0);
    if (shadowed) return c;
    Vec3 Ld = L.pos - P;
    double r = vlen(Ld);
    if (r < 1e-9) return c;
    Ld = Ld * (1.0 / r);
    double ndl = dot(N, Ld);
    if (ndl <= 0.0) return c;
    double atten = 1.0 / (L.kc + L.kl * r + L.kq * r * r);
    Vec3 dif(KdEff.x * L.color.x, KdEff.y * L.color.y, KdEff.z * L.color.z);
    c = c + dif * (ndl * atten);
    Vec3 R = N * (2.0 * ndl) - Ld;
    double rv = dot(R, V);
    if (rv > 0.0) {
        double f = pow(rv, shin) * atten;
        c = c + Vec3(Ks.x * L.color.x, Ks.y * L.color.y, Ks.z * L.color.z) * f;
    }
    return c;
}

/*==============================================================================
  4. 相机与投影（针孔透视；像素坐标：x 向右、y 向下，行 0 在顶部）
==============================================================================*/
struct Camera {
    Vec3 eye, center, up;
    double fovY;        /* 垂直视场角（度） */
    int W, H;
    Vec3 f, r, u;       /* 前 / 右 / 上 三个单位基向量 */
    Camera() : eye(0.6, 3.4, 8.6), center(0, 1, 0), up(0, 1, 0), fovY(45.0), W(800), H(600) {}
    void setup() {
        f = vnorm(center - eye);
        r = vnorm(cross(f, up));
        u = cross(r, f);
    }
    double focal() const { return 0.5 * H / tan(fovY * M_PI / 360.0); }
    /* 世界坐标 -> 屏幕像素 (sx, sy) 与沿光轴深度 w；w<=0 表示在相机后面 */
    bool project(const Vec3& p, double& sx, double& sy, double& w) const {
        Vec3 d = p - eye;
        double xv = dot(d, r), yv = dot(d, u);
        w = dot(d, f);
        if (w < 1e-4) return false;
        sx = 0.5 * W + xv * focal() / w;
        sy = 0.5 * H - yv * focal() / w;
        return true;
    }
};

/*==============================================================================
  5. 场景：承影面（棋盘纹理）、地球仪（earth.bmp）、可移动挡板（薄板）
==============================================================================*/
struct Vtx {
    Vec3 p, n;   /* 世界坐标、世界空间单位法向 */
    Vec2 uv;
    Vtx() {}
    Vtx(const Vec3& a, const Vec3& b, const Vec2& c) : p(a), n(b), uv(c) {}
};

struct SceneMesh {
    std::vector<Vtx> tri;   /* 每 3 个 Vtx 一个三角形 */
    Material mat;
    int objectID;
    bool movable;           /* 挡板：世界坐标 = 顶点 + 当前偏移 */
    SceneMesh() : objectID(0), movable(false) {}
};

static Texture    g_tex[2];          /* 0 棋盘 checker.bmp  1 地球仪 earth.bmp */
static SceneMesh  g_meshes[3];       /* 0 承影面  1 地球仪  2 可移动挡板 */
static Light      g_lights[2];       /* 0 顶灯 L0（主光）  1 可移动点光源 L1（默认关闭） */
static AreaLight  g_area;            /* 天花板面光源（默认开启） */
static int        g_lightSel = 0;    /* 当前 q/w/a/d/e 控制的光源编号 */
static Vec3       g_ambient(0.063, 0.063, 0.063);   /* 环境项 Ka(0.35) ⊙ Ia(0.18) */
static Camera     g_cam;             /* 实验二固定机位 E */
static Camera     g_scam[3];         /* 光源相机：0/1 点光源，2 面光源中心 */
static DepthBuffer g_zbuf;           /* 相机深度缓冲 800×600 */
static DepthBuffer g_smap[3];        /* 光源深度图：0/1 点光源 1024²，2 面光源中心 512² */
static std::vector<unsigned char> g_color;  /* 彩色画面 RGB8 */
static std::vector<unsigned char> g_disp;   /* 当前显示缓冲 RGB8 */

static const int   VIEW_W = 800, VIEW_H = 600;
static const int   SMAP_RES = 1024;
static const int   SMAP_AREA = 512;
static const double SHADOW_BIAS = 0.06;     /* 阴影深度偏移（世界单位，沿光轴） */
static const double NEAR_W = 0.1;           /* 近平面（观察空间 w 下限） */

static int  g_shade = 2;            /* 0 Flat / 1 Gouraud / 2 Phong */
static bool g_texOn = true;
static bool g_shadows = true;
static int  g_view = 0;             /* 0 彩色 / 1 左彩右光源深度图 / 2 仅光源深度图 */
static int  g_pose = 0;             /* 0 挡板 A（挡光） / 1 挡板 B（移开） */

static const char* SM_NAME[3]   = { "Flat", "Gouraud", "Phong" };
static const char* VIEW_NAME[3] = { "彩色画面", "左彩右光源深度图", "仅光源深度图" };
static const Vec3  LIGHT_COLS[3] = { Vec3(1.00, 0.96, 0.90), Vec3(1.00, 1.00, 1.00), Vec3(0.62, 0.78, 1.00) };


/* 挡板两个位姿的中心偏移：A 挡在灯到地面之间；B 抬到右上方移出光路 */
static Vec3 occluderOffset(int pose) {
    return (pose == 0) ? Vec3(-0.95, 2.20, 2.43) : Vec3(1.90, 4.80, 0.50);
}
static inline Vec3 meshWorld(const Vtx& v, int mi) {
    return g_meshes[mi].movable ? (v.p + occluderOffset(g_pose)) : v.p;
}

/* 追加一个三角形 */
static void addTri(SceneMesh& m, const Vtx& a, const Vtx& b, const Vtx& c) {
    m.tri.push_back(a); m.tri.push_back(b); m.tri.push_back(c);
}

/* 承影面：y=0 的水平地面，half×half，cells×cells 格；UV 取 (x,z) 归一化 */
static void buildGround() {
    SceneMesh& m = g_meshes[0];
    m = SceneMesh();
    m.objectID = 10;
    m.mat.Kd = Vec3(0.85, 0.85, 0.85);
    m.mat.Ks = Vec3(0.05, 0.05, 0.05);
    m.mat.shin = 8.0;
    m.mat.texId = 0;              /* 棋盘 */
    m.mat.uvScale = 4.0;
    const double half = 4.2;
    const int n = 6;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            double x0 = -half + 2 * half * i / n, x1 = -half + 2 * half * (i + 1) / n;
            double z0 = -half + 2 * half * j / n, z1 = -half + 2 * half * (j + 1) / n;
            Vec3 nrm(0, 1, 0);
            Vtx a(Vec3(x0, 0, z0), nrm, Vec2((double)i / n, (double)j / n));
            Vtx b(Vec3(x0, 0, z1), nrm, Vec2((double)i / n, (double)(j + 1) / n));
            Vtx c(Vec3(x1, 0, z1), nrm, Vec2((double)(i + 1) / n, (double)(j + 1) / n));
            Vtx d(Vec3(x1, 0, z0), nrm, Vec2((double)(i + 1) / n, (double)j / n));
            addTri(m, a, b, c);
            addTri(m, a, c, d);
        }
}

/* 地球仪：UV 球，r=1.15，球心 (-1.7, 1.15, 0)；等距圆柱贴图 earth.bmp
   u = 经度/2π（向右增加），v = 纬度（南极 0 → 北极 1） */
static void buildGlobe() {
    SceneMesh& m = g_meshes[1];
    m = SceneMesh();
    m.objectID = 20;
    m.mat.Kd = Vec3(1.0, 1.0, 1.0);
    m.mat.Ks = Vec3(0.35, 0.35, 0.35);
    m.mat.shin = 30.0;
    m.mat.texId = 1;              /* 地球仪 */
    m.mat.uvScale = 1.0;
    const double r = 1.15;
    const Vec3 c(-1.7, 1.15, 0.0);
    const int nLon = 48, nLat = 24;
    struct SV { Vec3 p, n; Vec2 uv; };
    std::vector<SV> grid((size_t)(nLat + 1) * (nLon + 1));
    for (int i = 0; i <= nLat; ++i) {
        double lat = -0.5 * M_PI + M_PI * i / nLat;
        for (int j = 0; j <= nLon; ++j) {
            double lon = 2.0 * M_PI * j / nLon;
            Vec3 dir(cos(lat) * sin(lon), sin(lat), cos(lat) * cos(lon));
            SV& s = grid[(size_t)i * (nLon + 1) + j];
            s.p = c + dir * r;
            s.n = dir;
            s.uv = Vec2((double)j / nLon, (double)i / nLat);
        }
    }
    for (int i = 0; i < nLat; ++i)
        for (int j = 0; j < nLon; ++j) {
            const SV& a = grid[(size_t)i * (nLon + 1) + j];
            const SV& b = grid[(size_t)i * (nLon + 1) + j + 1];
            const SV& c2 = grid[(size_t)(i + 1) * (nLon + 1) + j + 1];
            const SV& d = grid[(size_t)(i + 1) * (nLon + 1) + j];
            addTri(m, Vtx(a.p, a.n, a.uv), Vtx(b.p, b.n, b.uv), Vtx(c2.p, c2.n, c2.uv));
            addTri(m, Vtx(a.p, a.n, a.uv), Vtx(c2.p, c2.n, c2.uv), Vtx(d.p, d.n, d.uv));
        }
}

/* 可移动挡板：硬边薄板 1.6 × 0.12 × 1.1（6 面各 4 个独立顶点，面法向） */
static void buildOccluder() {
    SceneMesh& m = g_meshes[2];
    m = SceneMesh();
    m.objectID = 60;
    m.movable = true;
    m.mat.Kd = Vec3(0.20, 0.26, 0.36);
    m.mat.Ks = Vec3(0.35, 0.35, 0.35);
    m.mat.shin = 28.0;
    m.mat.texId = -1;
    const double hx = 0.8, hy = 0.06, hz = 0.55;
    struct FD { Vec3 o, u, v, n; };
    FD faces[6] = {
        { Vec3(-hx, -hy,  hz), Vec3(2 * hx, 0, 0), Vec3(0, 2 * hy, 0), Vec3( 0,  0,  1) },
        { Vec3( hx, -hy, -hz), Vec3(-2 * hx, 0, 0), Vec3(0, 2 * hy, 0), Vec3( 0,  0, -1) },
        { Vec3( hx, -hy,  hz), Vec3(0, 0, -2 * hz), Vec3(0, 2 * hy, 0), Vec3( 1,  0,  0) },
        { Vec3(-hx, -hy, -hz), Vec3(0, 0, 2 * hz), Vec3(0, 2 * hy, 0), Vec3(-1,  0,  0) },
        { Vec3(-hx,  hy,  hz), Vec3(2 * hx, 0, 0), Vec3(0, 0, -2 * hz), Vec3( 0,  1,  0) },
        { Vec3(-hx, -hy, -hz), Vec3(2 * hx, 0, 0), Vec3(0, 0, 2 * hz), Vec3( 0, -1,  0) }
    };
    for (int f = 0; f < 6; ++f) {
        const FD& q = faces[f];
        Vtx a(q.o, q.n, Vec2(0, 0));
        Vtx b(q.o + q.u, q.n, Vec2(1, 0));
        Vtx c(q.o + q.u + q.v, q.n, Vec2(1, 1));
        Vtx d(q.o + q.v, q.n, Vec2(0, 1));
        addTri(m, a, b, c);
        addTri(m, a, c, d);
    }
}

static void buildScene() {
    buildGround();
    buildGlobe();
    buildOccluder();
}

/* 地面点 S：从主光过挡板中心 C 的射线，与承影面 y=0 的交点 */
static Vec3 computeS() {
    Vec3 C = occluderOffset(0);
    const Vec3& Q = g_lights[0].pos;
    Vec3 d = C - Q;
    if (fabs(d.y) < 1e-9) return Vec3(0, 0, 0);
    double t = -Q.y / d.y;
    return Q + d * t;
}

/*==============================================================================
  6. 光栅化与着色
==============================================================================*/
struct CVert {
    double xv, yv, w;   /* 观察空间坐标：xv/w、yv/w 是投影平面坐标；w 为沿光轴深度 */
    Vec3 p, n;          /* 世界坐标、法向 */
    Vec2 uv;
};

/* 近平面裁剪（w >= NEAR_W）：三角形 -> 3 或 4 个顶点 */
static int clipNear(const Camera& cam, const Vtx* tri, CVert* poly) {
    CVert v[3];
    for (int i = 0; i < 3; ++i) {
        v[i].p = tri[i].p; v[i].n = tri[i].n; v[i].uv = tri[i].uv;
        Vec3 d = tri[i].p - cam.eye;
        v[i].xv = dot(d, cam.r); v[i].yv = dot(d, cam.u); v[i].w = dot(d, cam.f);
    }
    int np = 0;
    for (int i = 0; i < 3; ++i) {
        const CVert& a = v[i];
        const CVert& b = v[(i + 1) % 3];
        bool ina = a.w >= NEAR_W, inb = b.w >= NEAR_W;
        if (ina) poly[np++] = a;
        if (ina != inb) {
            double t = (NEAR_W - a.w) / (b.w - a.w);
            CVert c;
            c.xv = a.xv + (b.xv - a.xv) * t;
            c.yv = a.yv + (b.yv - a.yv) * t;
            c.w  = a.w  + (b.w  - a.w)  * t;
            c.p  = a.p  + (b.p  - a.p)  * t;
            c.n  = a.n  + (b.n  - a.n)  * t;
            c.uv = Vec2(a.uv.u + (b.uv.u - a.uv.u) * t, a.uv.v + (b.uv.v - a.uv.v) * t);
            poly[np++] = c;
        }
    }
    return np;
}

static inline void toScreen(const Camera& cam, const CVert& v, double& sx, double& sy) {
    double f = cam.focal();
    sx = 0.5 * cam.W + v.xv * f / v.w;
    sy = 0.5 * cam.H - v.yv * f / v.w;
}

/* 只写深度（光源阴影图第一趟用）：三角形 (a,b,c) */
static void rasterDepthTri(const Camera& cam, DepthBuffer& db,
                           const CVert& a, const CVert& b, const CVert& c,
                           double ax, double ay, double bx, double by, double cx, double cy)
{
    double minx = std::min(ax, std::min(bx, cx)), maxx = std::max(ax, std::max(bx, cx));
    double miny = std::min(ay, std::min(by, cy)), maxy = std::max(ay, std::max(by, cy));
    int x0 = (int)floor(minx), x1 = (int)ceil(maxx);
    int y0 = (int)floor(miny), y1 = (int)ceil(maxy);
    if (x1 < 0 || y1 < 0 || x0 >= db.W || y0 >= db.H) return;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 > db.W - 1) x1 = db.W - 1; if (y1 > db.H - 1) y1 = db.H - 1;
    double d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if (fabs(d) < 1e-12) return;
    double invd = 1.0 / d;
    for (int y = y0; y <= y1; ++y) {
        double py = y + 0.5;
        for (int x = x0; x <= x1; ++x) {
            double px = x + 0.5;
            double l0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) * invd;
            double l1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) * invd;
            double l2 = 1.0 - l0 - l1;
            if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) continue;
            double invW = l0 / a.w + l1 / b.w + l2 / c.w;
            if (invW <= 1e-12) continue;
            double wDepth = 1.0 / invW;
            db.testAndSet(x, y, wDepth);
        }
    }
}

/* 光照计算用：给定表面点与属性，返回最终线性 RGB，并给出是否被遮挡 */
static bool   g_probeActive = false;
static int    g_probeX = -1, g_probeY = -1;

struct Probe {
    bool valid;
    int x, y;
    double camDepth;
    Vec3 Pworld, Nworld;
    Vec2 uv;
    bool textured;
    Vec3 texLinear;
    double zL, zS, bias;
    int tx, ty;
    bool shadowed;
    Vec3 linearRGB;
    Probe() { valid = false; x = y = -1; camDepth = 0; textured = false; zL = zS = bias = 0; tx = ty = -1; shadowed = false; }
};
static Probe g_probe;

/* 阴影测试：用第 slot 张光源深度图（0/1 点光源，2 面光源中心）做 2x2 PCF 比较。
   slot 的光源相机/深度图由 buildShadowMap() 每帧生成。 */
static bool shadowedAt(int slot, const Vec3& P, const Vec3& N) {
    if (!g_shadows) return false;
    Vec3 Pb = P + N * 0.01;
    double sx, sy, wP;
    if (!g_scam[slot].project(Pb, sx, sy, wP)) return false;
    double gx = sx - 0.5, gy = sy - 0.5;
    int x0 = (int)floor(gx), y0 = (int)floor(gy);
    double fx = gx - x0, fy = gy - y0;
    double acc = 0.0;
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 2; ++i) {
            int tx = x0 + i, ty = y0 + j;
            double wS = g_smap[slot].at(tx, ty);
            double wgt = (i ? fx : 1.0 - fx) * (j ? fy : 1.0 - fy);
            double sh = (wS < 1e29 && wP > wS + SHADOW_BIAS) ? 1.0 : 0.0;
            acc += wgt * sh;
        }
    return acc > 0.5;
}

/* 天花板面光源的直接光贡献：矩形面板按 N×N 个采样点求和（与点光源同一套 N·L / 高光公式）。
   每个采样点是面板上一点的小面元（等权 1/N²），位置 = pos + (u, 0, v)（水平面板，不衰减）。 */
static Vec3 shadeArea(const Vec3& P, const Vec3& N, const Vec3& V,
                      const Vec3& KdEff, const Vec3& Ks, double shin)
{
    int n = g_area.N;
    if (n < 1) n = 1;
    if (n > 5) n = 5;
    double inv = 1.0 / (double)(n * n);
    Vec3 acc(0, 0, 0);
    for (int j = 0; j < n; ++j) {
        double v = (n == 1) ? 0.0 : (-1.0 + 2.0 * (j + 0.5) / n) * g_area.halfZ;
        for (int i = 0; i < n; ++i) {
            double u = (n == 1) ? 0.0 : (-1.0 + 2.0 * (i + 0.5) / n) * g_area.halfX;
            Vec3 Sq = g_area.pos + Vec3(u, 0.0, v);
            Vec3 D = Sq - P;
            double r = vlen(D);
            if (r < 1e-9) continue;
            Vec3 Ld = D * (1.0 / r);
            double ndl = dot(N, Ld);
            if (ndl <= 0.0) continue;
            Vec3 dif(KdEff.x * g_area.color.x, KdEff.y * g_area.color.y, KdEff.z * g_area.color.z);
            acc = acc + dif * (ndl * inv);
            Vec3 R = N * (2.0 * ndl) - Ld;
            double rv = dot(R, V);
            if (rv > 0.0) {
                double f = pow(rv, shin) * inv;
                acc = acc + Vec3(Ks.x * g_area.color.x, Ks.y * g_area.color.y, Ks.z * g_area.color.z) * f;
            }
        }
    }
    return acc;
}

/* 场景着色（多光源求和）：环境项 + 两盏点光源（各自阴影）+ 天花板面光源（中心阴影图）。
   被某光源遮挡时只去掉该光源的贡献；面光源被中心阴影挡住时整块不贡献（近似）。
   anyShadowed（可空）返回"至少被一个光源遮挡"。 */
static Vec3 shadeSurface(const Vec3& P, const Vec3& N, const Vec3& V,
                         const Vec3& KdEff, const Vec3& Ks, double shin, bool* anyShadowed)
{
    Vec3 c = g_ambient;
    bool any = false;
    for (int li = 0; li < 2; ++li) {
        const Light& L = g_lights[li];
        if (!L.enabled) continue;
        bool sh = g_shadows && shadowedAt(li, P, N);
        if (sh) any = true;
        c = c + shadePhong(P, N, V, KdEff, Ks, shin, L, sh);
    }
    if (g_area.enabled) {
        bool shA = g_shadows && shadowedAt(2, P, N);
        if (shA) any = true;
        else c = c + shadeArea(P, N, V, KdEff, Ks, shin);
    }
    if (anyShadowed) *anyShadowed = any;
    return c;
}

/* 某表面点的漫反射系数：Kd（关纹理 / 无纹理）或 Kd ⊙ 纹理采样（线性 RGB） */
static Vec3 kdEffAt(const Material& mat, const Vec2& uv, Vec3* texOut, bool* textured) {
    const Texture* t = (mat.texId >= 0 && mat.texId < 2) ? &g_tex[mat.texId] : 0;
    if (g_texOn && t && t->ok()) {
        Vec3 T = t->sample(uv.u * mat.uvScale, uv.v * mat.uvScale);
        if (texOut) *texOut = T;
        if (textured) *textured = true;
        return Vec3(mat.Kd.x * T.x, mat.Kd.y * T.y, mat.Kd.z * T.z);
    }
    if (texOut) *texOut = Vec3(1, 1, 1);
    if (textured) *textured = false;
    return mat.Kd;
}

/* 探针记录（实验二）：同一像素的相机深度、纹理采样、光源空间深度、阴影图深度与判定 */
static void captureProbe(int x, int y, double camDepth, const Vec3& P, const Vec3& N,
                         const Vec2& uv, const Material& mat, const Vec3& finalCol)
{
    Probe& pr = g_probe;
    pr = Probe();
    pr.valid = true;
    pr.x = x; pr.y = y;
    pr.camDepth = camDepth;
    pr.Pworld = P; pr.Nworld = N;
    pr.uv = uv;
    Vec3 T(1, 1, 1); bool textured = false;
    kdEffAt(mat, uv, &T, &textured);
    pr.texLinear = T; pr.textured = textured;
    Vec3 Pb = P + N * 0.01;
    double sx, sy, wP;
    if (g_scam[0].project(Pb, sx, sy, wP)) {
        pr.zL = wP;
        pr.tx = (int)floor(sx); pr.ty = (int)floor(sy);
        pr.zS = g_smap[0].at(pr.tx, pr.ty);
    }
    pr.bias = SHADOW_BIAS;
    pr.shadowed = shadowedAt(0, P, N);
    pr.linearRGB = finalCol;
}

/* 相机视角：三角形着色 + 光栅化 + 深度测试 + 探针。
   mode 0 Flat / 1 Gouraud / 2 Phong；三种着色都调用 shadeSurface（含全部光源与阴影）。 */
static void rasterShadeTri(const Camera& cam, DepthBuffer& zbuf, std::vector<unsigned char>& img,
                           const CVert& a, const CVert& b, const CVert& c,
                           const SceneMesh& mesh, int mode)
{
    double ax, ay, bx, by, cx, cy;
    toScreen(cam, a, ax, ay); toScreen(cam, b, bx, by); toScreen(cam, c, cx, cy);
    double minx = std::min(ax, std::min(bx, cx)), maxx = std::max(ax, std::max(bx, cx));
    double miny = std::min(ay, std::min(by, cy)), maxy = std::max(ay, std::max(by, cy));
    int x0 = (int)floor(minx), x1 = (int)ceil(maxx);
    int y0 = (int)floor(miny), y1 = (int)ceil(maxy);
    if (x1 < 0 || y1 < 0 || x0 >= cam.W || y0 >= cam.H) return;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 > cam.W - 1) x1 = cam.W - 1; if (y1 > cam.H - 1) y1 = cam.H - 1;
    double d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if (fabs(d) < 1e-12) return;
    double invd = 1.0 / d;

    /* Flat：整面在代表点求一次（用三顶点法向平均作为面法向，避免绕向问题） */
    Vec3 flatCol(0, 0, 0);
    if (mode == 0) {
        Vec3 Pc = (a.p + b.p + c.p) * (1.0 / 3.0);
        Vec3 Nf = vnorm(a.n + b.n + c.n);
        Vec2 uvc((a.uv.u + b.uv.u + c.uv.u) / 3.0, (a.uv.v + b.uv.v + c.uv.v) / 3.0);
        Vec3 Vc = vnorm(cam.eye - Pc);
        Vec3 KdE = kdEffAt(mesh.mat, uvc, 0, 0);
        flatCol = shadeSurface(Pc, Nf, Vc, KdE, mesh.mat.Ks, mesh.mat.shin, 0);
    }
    /* Gouraud：三个顶点各求一次，片元内插值颜色 */
    Vec3 gc[3];
    if (mode == 1) {
        const CVert* vs[3] = { &a, &b, &c };
        for (int i = 0; i < 3; ++i) {
            Vec3 Ni = vnorm(vs[i]->n);
            Vec3 Vi = vnorm(cam.eye - vs[i]->p);
            Vec3 KdE = kdEffAt(mesh.mat, vs[i]->uv, 0, 0);
            gc[i] = shadeSurface(vs[i]->p, Ni, Vi, KdE, mesh.mat.Ks, mesh.mat.shin, 0);
        }
    }

    for (int y = y0; y <= y1; ++y) {
        double py = y + 0.5;
        for (int x = x0; x <= x1; ++x) {
            double px = x + 0.5;
            double l0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) * invd;
            double l1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) * invd;
            double l2 = 1.0 - l0 - l1;
            if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) continue;
            double invW = l0 / a.w + l1 / b.w + l2 / c.w;
            if (invW <= 1e-12) continue;
            double wDepth = 1.0 / invW;
            if (wDepth >= zbuf.at(x, y)) continue;          /* 深度测试 */
            zbuf.testAndSet(x, y, wDepth);

            /* 透视正确插值权重 */
            double q0 = (l0 / a.w) / invW, q1 = (l1 / b.w) / invW, q2 = (l2 / c.w) / invW;
            Vec3 P = a.p * q0 + b.p * q1 + c.p * q2;
            Vec2 uv(a.uv.u * q0 + b.uv.u * q1 + c.uv.u * q2,
                    a.uv.v * q0 + b.uv.v * q1 + c.uv.v * q2);

            Vec3 col;
            if (mode == 2) {
                Vec3 N = vnorm(a.n * q0 + b.n * q1 + c.n * q2);
                Vec3 V = vnorm(cam.eye - P);
                Vec3 KdE = kdEffAt(mesh.mat, uv, 0, 0);
                col = shadeSurface(P, N, V, KdE, mesh.mat.Ks, mesh.mat.shin, 0);
            } else if (mode == 1) {
                col = gc[0] * q0 + gc[1] * q1 + gc[2] * q2;
            } else {
                col = flatCol;
            }

            unsigned char b3[3];
            rgbToByte(col, b3);
            size_t id = ((size_t)y * cam.W + x) * 3;
            img[id] = b3[0]; img[id + 1] = b3[1]; img[id + 2] = b3[2];

            if (g_probeActive && x == g_probeX && y == g_probeY) {
                Vec3 N = vnorm(a.n * q0 + b.n * q1 + c.n * q2);
                captureProbe(x, y, wDepth, P, N, uv, mesh.mat, col);
            }
        }
    }
}

/*==============================================================================
  7. 阴影映射：光源相机 + 光源深度图（第一趟）
==============================================================================*/
/* 光源相机（slot：0/1 点光源位置 Q；2 面光源中心 Q）：
   眼睛在 Q，看向"静态网格（承影面 + 地球仪）"的包围盒中心；视场角按静态顶点相对光轴的
   最大张角求。不含可移动挡板，所以只移动挡板时光源相机不变 —— 实验二里 S 的
   光源空间深度 zL 才能保持不变。res 为阴影图分辨率（点光源 1024，面光源中心 512）。 */
static void buildLightCamera(int slot, const Vec3& Q, int res) {
    Vec3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
    for (int mi = 0; mi < 2; ++mi)
        for (size_t i = 0; i < g_meshes[mi].tri.size(); ++i) {
            const Vec3& p = g_meshes[mi].tri[i].p;
            if (p.x < lo.x) lo.x = p.x; if (p.x > hi.x) hi.x = p.x;
            if (p.y < lo.y) lo.y = p.y; if (p.y > hi.y) hi.y = p.y;
            if (p.z < lo.z) lo.z = p.z; if (p.z > hi.z) hi.z = p.z;
        }
    Vec3 c = (lo + hi) * 0.5;
    Vec3 f = vnorm(c - Q);
    if (vlen(f) < 1e-9) f = Vec3(0, -1, 0);
    double maxTan = 0.2;
    for (int mi = 0; mi < 2; ++mi)
        for (size_t i = 0; i < g_meshes[mi].tri.size(); ++i) {
            Vec3 d = g_meshes[mi].tri[i].p - Q;
            double dz = dot(d, f);
            if (dz <= 1e-3) continue;
            double p2 = dot(d, d) - dz * dz;
            double t = (p2 > 0.0) ? sqrt(p2) / dz : 0.0;
            if (t > maxTan) maxTan = t;
        }
    double fovY = 2.0 * atan(maxTan * 1.12 + 0.02) * 180.0 / M_PI;
    if (fovY < 10.0) fovY = 10.0;
    if (fovY > 150.0) fovY = 150.0;
    Camera& lc = g_scam[slot];
    lc.eye = Q;
    lc.center = c;
    lc.up = (fabs(f.y) > 0.98) ? Vec3(0, 0, -1) : Vec3(0, 1, 0);
    lc.fovY = fovY;
    lc.W = res; lc.H = res;
    lc.setup();
}

/* 第一趟：从 slot 号光源视角把所有三角形（含挡板）只写深度，得到该光源的深度图 g_smap[slot] */
static void buildShadowMap(int slot, const Vec3& Q, int res) {
    buildLightCamera(slot, Q, res);
    DepthBuffer& sm = g_smap[slot];
    sm.clear();
    for (int mi = 0; mi < 3; ++mi) {
        const SceneMesh& mesh = g_meshes[mi];
        for (size_t t = 0; t + 2 < mesh.tri.size(); t += 3) {
            Vtx tri[3];
            for (int k = 0; k < 3; ++k) {
                tri[k] = mesh.tri[t + k];
                tri[k].p = meshWorld(mesh.tri[t + k], mi);
            }
            CVert poly[4];
            int np = clipNear(g_scam[slot], tri, poly);
            if (np < 3) continue;
            double sx[4], sy[4];
            for (int i = 0; i < np; ++i) toScreen(g_scam[slot], poly[i], sx[i], sy[i]);
            for (int k = 1; k + 1 < np; ++k)
                rasterDepthTri(g_scam[slot], sm, poly[0], poly[k], poly[k + 1],
                               sx[0], sy[0], sx[k], sy[k], sx[k + 1], sy[k + 1]);
        }
    }
}

/* 光源深度图转灰度：越近越亮，无几何处为黑（给深度图显示与保存用） */
static void lightDepthGray(int slot, std::vector<unsigned char>& gray) {
    const DepthBuffer& sm = g_smap[slot];
    gray.assign((size_t)sm.W * sm.H, 0);
    double lo = 1e30, hi = -1e30;
    for (size_t i = 0; i < sm.z.size(); ++i) {
        double d = (double)sm.z[i];
        if (d < 1e29) { if (d < lo) lo = d; if (d > hi) hi = d; }
    }
    if (hi <= lo) return;
    for (size_t i = 0; i < sm.z.size(); ++i) {
        double d = (double)sm.z[i];
        if (d > 1e29) { gray[i] = 0; continue; }
        double t = (d - lo) / (hi - lo);
        gray[i] = (unsigned char)((1.0 - t) * 255.0 + 0.5);
    }
}

/*==============================================================================
  8. 渲染一帧：彩色画面 + 光源深度图 + 合成显示缓冲 + 表面点探针
==============================================================================*/
static void renderFrame() {
    /* 每盏启用的光源各建一张深度图：0/1 点光源，2 面光源中心 */
    if (g_shadows) {
        for (int li = 0; li < 2; ++li)
            if (g_lights[li].enabled) buildShadowMap(li, g_lights[li].pos, SMAP_RES);
        if (g_area.enabled) buildShadowMap(2, g_area.pos, SMAP_AREA);
    }

    g_color.assign((size_t)VIEW_W * VIEW_H * 3, 0);
    for (size_t i = 0; i < (size_t)VIEW_W * VIEW_H; ++i) {
        g_color[i * 3 + 0] = 232; g_color[i * 3 + 1] = 234; g_color[i * 3 + 2] = 236;
    }
    g_zbuf.clear();
    g_probe = Probe();

    /* 探针像素 = 地面点 S（挡板位姿 A 的阴影中心）在当前机位下的投影。
       S 只由灯和挡板位姿 A 决定，所以只移动挡板时探针像素不变。 */
    {
        Vec3 S = computeS();
        double sx, sy, w;
        if (g_cam.project(S, sx, sy, w)) {
            g_probeX = (int)floor(sx); g_probeY = (int)floor(sy);
            g_probeActive = true;
        } else {
            g_probeActive = false;
        }
    }

    for (int mi = 0; mi < 3; ++mi) {
        const SceneMesh& mesh = g_meshes[mi];
        for (size_t t = 0; t + 2 < mesh.tri.size(); t += 3) {
            Vtx tri[3];
            for (int k = 0; k < 3; ++k) {
                tri[k] = mesh.tri[t + k];
                tri[k].p = meshWorld(mesh.tri[t + k], mi);
            }
            CVert poly[4];
            int np = clipNear(g_cam, tri, poly);
            if (np < 3) continue;
            for (int k = 1; k + 1 < np; ++k)
                rasterShadeTri(g_cam, g_zbuf, g_color, poly[0], poly[k], poly[k + 1], mesh, g_shade);
        }
    }
    g_probeActive = false;

    /* 显示缓冲：0 彩色 / 1 左彩右光源深度图 / 2 仅光源深度图 */
    g_disp = g_color;
    if (g_view != 0) {
        std::vector<unsigned char> gray;
        if (g_shadows) lightDepthGray(0, gray);
        else gray.assign((size_t)SMAP_RES * SMAP_RES, 0);
        for (int y = 0; y < VIEW_H; ++y)
            for (int x = 0; x < VIEW_W; ++x) {
                bool useDepth = (g_view == 2) || (g_view == 1 && x >= VIEW_W / 2);
                if (!useDepth) continue;
                int sx, sy;
                if (g_view == 2) {
                    sx = x * SMAP_RES / VIEW_W; sy = y * SMAP_RES / VIEW_H;
                } else {
                    sx = (x - VIEW_W / 2) * SMAP_RES / (VIEW_W / 2); sy = y * SMAP_RES / VIEW_H;
                }
                unsigned char g = gray[(size_t)sy * SMAP_RES + sx];
                size_t id = ((size_t)y * VIEW_W + x) * 3;
                g_disp[id] = g; g_disp[id + 1] = g; g_disp[id + 2] = g;
            }
    }
}

/*==============================================================================
  9. 输出与探针打印（实验二的记录）
==============================================================================*/
static bool savePPM(const char* path, const unsigned char* rgb, int w, int h) {
    FILE* f = fopen(path, "wb");
    if (!f) { printf("无法写入 %s\n", path); return false; }
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    fwrite(rgb, 1, (size_t)w * h * 3, f);
    fclose(f);
    printf("已保存 %s (%dx%d)\n", path, w, h);
    return true;
}

static bool saveLightDepthPPM(const char* path) {
    std::vector<unsigned char> gray;
    if (g_shadows) lightDepthGray(0, gray);
    else gray.assign((size_t)SMAP_RES * SMAP_RES, 0);
    std::vector<unsigned char> rgb((size_t)SMAP_RES * SMAP_RES * 3);
    for (size_t i = 0; i < gray.size(); ++i) { rgb[i * 3] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = gray[i]; }
    return savePPM(path, rgb.data(), SMAP_RES, SMAP_RES);
}

static double luma(const Vec3& c) { return 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z; }

/* 两帧 RGB8 缓冲的差异像素数（任一通道差 > 2 记一次） */
static int diffPixels(const std::vector<unsigned char>& a, const std::vector<unsigned char>& b) {
    if (a.size() != b.size()) return -1;
    int n = 0;
    for (size_t i = 0; i + 2 < a.size(); i += 3) {
        int d0 = abs((int)a[i] - (int)b[i]);
        int d1 = abs((int)a[i + 1] - (int)b[i + 1]);
        int d2 = abs((int)a[i + 2] - (int)b[i + 2]);
        if (d0 > 2 || d1 > 2 || d2 > 2) ++n;
    }
    return n;
}
static double meanLuma(const std::vector<unsigned char>& img) {
    if (img.empty()) return 0.0;
    double acc = 0.0;
    size_t n = img.size() / 3;
    for (size_t i = 0; i < n; ++i)
        acc += 0.2126 * img[i * 3] + 0.7152 * img[i * 3 + 1] + 0.0722 * img[i * 3 + 2];
    return acc / (double)n;
}

static void printProbe() {
    const Probe& p = g_probe;
    printf("---------------- 实验二探针：承影面上的表面点 S ----------------\n");
    if (!p.valid) {
        printf("  像素 (%d,%d) 没有命中表面（按 r 复位后重试）\n", g_probeX, g_probeY);
        return;
    }
    printf("  pixel=(%d,%d)  挡板位姿=%c  着色=%s\n", p.x, p.y, g_pose ? 'B' : 'A', SM_NAME[g_shade]);
    printf("  相机深度  camDepth = %.6f\n", p.camDepth);
    printf("  世界坐标  P = (%.5f, %.5f, %.5f)   N = (%.4f, %.4f, %.4f)\n",
           p.Pworld.x, p.Pworld.y, p.Pworld.z, p.Nworld.x, p.Nworld.y, p.Nworld.z);
    printf("  UV = (%.5f, %.5f)  textured = %d  纹理采样(线性RGB) = (%.5f, %.5f, %.5f)\n",
           p.uv.u, p.uv.v, (int)p.textured, p.texLinear.x, p.texLinear.y, p.texLinear.z);
    printf("  主光 L0 位置 = (%.3f, %.3f, %.3f)  光源空间深度 zL = %.6f\n",
           g_lights[0].pos.x, g_lights[0].pos.y, g_lights[0].pos.z, p.zL);
    printf("  阴影图 %dx%d  texel=(%d,%d)  该纹素深度 zS = %.6f  bias = %.3f\n",
           SMAP_RES, SMAP_RES, p.tx, p.ty, p.zS, p.bias);
    printf("  比较 zL > zS + bias ? %s   shadowed(2x2 PCF) = %d\n",
           (p.zL > p.zS + p.bias) ? "YES（被遮挡）" : "NO（受光）", (int)p.shadowed);
    printf("  线性 RGB = (%.5f, %.5f, %.5f)  luma = %.5f\n",
           p.linearRGB.x, p.linearRGB.y, p.linearRGB.z, luma(p.linearRGB));
}

/*==============================================================================
  10. 交互状态与 GLUT 窗口
==============================================================================*/
static int g_hud = 1;

static void updateLightFromAzH() {
    Light& L = g_lights[g_lightSel];
    double a = L.az * M_PI / 180.0;
    L.pos = Vec3(L.r * sin(a), L.h, L.r * cos(a));
}

static void resetAll() {
    /* 主光 L0（顶灯）：(-3.2, 5.6, 3.4)，暖白，默认开启 */
    g_lights[0] = Light();
    /* 第二点光源 L1（PPT 的"新的可移动点光源"）：(3.6, 4.2, -2.8)，冷蓝，默认关闭（按 9 开） */
    g_lights[1] = Light();
    g_lights[1].pos = Vec3(3.6, 4.2, -2.8);
    g_lights[1].az = atan2(3.6, -2.8) * 180.0 / M_PI;
    g_lights[1].h = 4.2;
    g_lights[1].r = sqrt(3.6 * 3.6 + 2.8 * 2.8);
    g_lights[1].colorIdx = 2;
    g_lights[1].color = LIGHT_COLS[2];
    g_lights[1].enabled = false;
    g_lightSel = 0;
    /* 天花板面光源：默认开启 */
    g_area = AreaLight();
    g_shade = 2; g_texOn = true; g_shadows = true; g_view = 0; g_pose = 0;
    renderFrame();
}

static void drawText2D(int x, int y, const char* s) {
    glRasterPos2i(x, y);
    for (const char* p = s; *p; ++p) glutBitmapCharacter(GLUT_BITMAP_8_BY_13, *p);
}

static void display() {
    glClearColor(1, 1, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, VIEW_W, 0, VIEW_H, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    /* 只用一个二维正投影 + GL_POINTS 把软件帧缓冲的像素画出来 */
    glPointSize(1.0f);
    glBegin(GL_POINTS);
    for (int y = 0; y < VIEW_H; ++y) {
        const unsigned char* row = &g_disp[(size_t)y * VIEW_W * 3];
        for (int x = 0; x < VIEW_W; ++x) {
            glColor3ub(row[x * 3], row[x * 3 + 1], row[x * 3 + 2]);
            glVertex2i(x, VIEW_H - 1 - y);
        }
    }
    glEnd();

    if (g_hud) {
        char line[256];
        int y = VIEW_H - 18;
        glColor3f(0, 0, 0);
        sprintf(line, "shading=%s  texture=%s  shadows=%s  view=%s  occluder pose=%c  probe=(%d,%d)",
                SM_NAME[g_shade], g_texOn ? "ON" : "OFF", g_shadows ? "ON" : "OFF",
                VIEW_NAME[g_view], g_pose ? 'B' : 'A', g_probeX, g_probeY);
        drawText2D(8, y, line); y -= 15;
        sprintf(line, "L0 %s (%.2f,%.2f,%.2f)  |  L1 %s (%.2f,%.2f,%.2f)  |  selected = L%d",
                g_lights[0].enabled ? "ON " : "OFF", g_lights[0].pos.x, g_lights[0].pos.y, g_lights[0].pos.z,
                g_lights[1].enabled ? "ON " : "OFF", g_lights[1].pos.x, g_lights[1].pos.y, g_lights[1].pos.z,
                g_lightSel);
        drawText2D(8, y, line); y -= 15;
        sprintf(line, "area light %s pos=(%.1f,%.1f,%.1f) half=(%.1f,%.1f) Il=(%.2f,%.2f,%.2f) %dx%d",
                g_area.enabled ? "ON " : "OFF", g_area.pos.x, g_area.pos.y, g_area.pos.z,
                g_area.halfX, g_area.halfZ, g_area.color.x, g_area.color.y, g_area.color.z, g_area.N, g_area.N);
        drawText2D(8, y, line); y -= 15;
        sprintf(line, "g shading | t texture | u shadow | o view | / occluder | q w a d e light | k select L0/L1 | 9 L1 on/off");
        drawText2D(8, y, line); y -= 15;
        sprintf(line, "; area on/off | [ ] area intensity | ' area height | l probe | O save depth | s save | r reset | h hud | ESC");
        drawText2D(8, y, line);
    }
    glutSwapBuffers();
}

static void keyboard(unsigned char key, int, int) {
    Light& L = g_lights[g_lightSel];
    switch (key) {
    case 27: exit(0); break;
    case 'g': case 'G':
        g_shade = (g_shade + 1) % 3;
        printf("[shading] %s\n", SM_NAME[g_shade]);
        break;
    case 't': case 'T':
        g_texOn = !g_texOn;
        printf("[texture] %s\n", g_texOn ? "ON" : "OFF");
        break;
    case 'u': case 'U':
        g_shadows = !g_shadows;
        printf("[shadow] %s\n", g_shadows ? "ON" : "OFF");
        break;
    case 'o':
        g_view = (g_view + 1) % 3;
        printf("[view] %s\n", VIEW_NAME[g_view]);
        break;
    case 'O':
        saveLightDepthPPM("shadowmap.ppm");
        return;
    case '/':
        g_pose ^= 1;
        printf("[occluder] 挡板位姿 %c\n", g_pose ? 'B' : 'A');
        break;
    case 'k': case 'K':
        g_lightSel ^= 1;
        printf("[light] 当前控制 L%d (%s)\n", g_lightSel, g_lights[g_lightSel].enabled ? "ON" : "OFF");
        break;
    case '9':
        g_lights[1].enabled = !g_lights[1].enabled;
        printf("[light] L1 %s\n", g_lights[1].enabled ? "ON" : "OFF");
        break;
    case 'q': case 'Q':
        L.az -= 5.0; updateLightFromAzH();
        printf("[light] L%d Q=(%.3f, %.3f, %.3f)\n", g_lightSel, L.pos.x, L.pos.y, L.pos.z);
        break;
    case 'w': case 'W':
        L.az += 5.0; updateLightFromAzH();
        printf("[light] L%d Q=(%.3f, %.3f, %.3f)\n", g_lightSel, L.pos.x, L.pos.y, L.pos.z);
        break;
    case 'a': case 'A':
        L.h -= 0.25; if (L.h < 0.5) L.h = 0.5; updateLightFromAzH();
        printf("[light] L%d Q=(%.3f, %.3f, %.3f)\n", g_lightSel, L.pos.x, L.pos.y, L.pos.z);
        break;
    case 'd': case 'D':
        L.h += 0.25; if (L.h > 12.0) L.h = 12.0; updateLightFromAzH();
        printf("[light] L%d Q=(%.3f, %.3f, %.3f)\n", g_lightSel, L.pos.x, L.pos.y, L.pos.z);
        break;
    case 'e': case 'E':
        L.colorIdx = (L.colorIdx + 1) % 3;
        L.color = LIGHT_COLS[L.colorIdx];
        printf("[light] L%d 光色编号 %d\n", g_lightSel, L.colorIdx);
        break;
    case ';':
        g_area.enabled = !g_area.enabled;
        printf("[area] %s\n", g_area.enabled ? "ON" : "OFF");
        break;
    case '[':
        g_area.color = g_area.color * 0.9;
        printf("[area] Il=(%.3f,%.3f,%.3f)\n", g_area.color.x, g_area.color.y, g_area.color.z);
        break;
    case ']':
        g_area.color = g_area.color * 1.1;
        printf("[area] Il=(%.3f,%.3f,%.3f)\n", g_area.color.x, g_area.color.y, g_area.color.z);
        break;
    case '\'':
        g_area.pos.y = (g_area.pos.y > 4.0) ? 3.6 : (g_area.pos.y > 3.0 ? 2.6 : 4.6);
        printf("[area] height %.2f\n", g_area.pos.y);
        break;
    case 'l': case 'L':
        printProbe();
        return;
    case 's':
        savePPM("frame.ppm", g_disp.data(), VIEW_W, VIEW_H);
        return;
    case 'h': case 'H':
        g_hud = !g_hud;
        break;
    case 'r': case 'R':
        resetAll();
        glutPostRedisplay();
        return;
    default:
        return;
    }
    renderFrame();
    glutPostRedisplay();
}

int main(int argc, char** argv) {
    if (!g_tex[0].load("textures/checker.bmp")) printf("[warn] textures/checker.bmp 读取失败（承影面将用纯色）\n");
    if (!g_tex[1].load("textures/earth.bmp"))   printf("[warn] textures/earth.bmp 读取失败（地球仪将用纯色）\n");
    buildScene();

    g_cam.eye = Vec3(0.6, 3.4, 8.6);      /* 实验二固定机位 E */
    g_cam.center = Vec3(0.0, 1.0, 0.0);
    g_cam.up = Vec3(0, 1, 0);
    g_cam.fovY = 45.0;
    g_cam.W = VIEW_W; g_cam.H = VIEW_H;
    g_cam.setup();

    g_zbuf.init(VIEW_W, VIEW_H);
    g_smap[0].init(SMAP_RES, SMAP_RES);
    g_smap[1].init(SMAP_RES, SMAP_RES);
    g_smap[2].init(SMAP_AREA, SMAP_AREA);

    resetAll();

    /* 无窗口自检：运行 `实验二.exe --test`，只跑实验二 A/B 两次并打印探针与断言 */
    if (argc > 1 && strcmp(argv[1], "--test") == 0) {
        printf("========== 实验二 无窗口自检 ==========\n");
        Probe pa = g_probe;
        printf("--- 挡板位姿 A（挡光）---\n");
        printProbe();
        savePPM("out_poseA.ppm", g_color.data(), VIEW_W, VIEW_H);
        saveLightDepthPPM("out_light_depth.ppm");
        g_pose = 1;
        renderFrame();
        Probe pb = g_probe;
        printf("--- 挡板位姿 B（移开）---\n");
        printProbe();
        savePPM("out_poseB.ppm", g_color.data(), VIEW_W, VIEW_H);
        int pass = 0, fail = 0;
#define CHECK(c, msg) do { if (c) { ++pass; printf("  [PASS] %s\n", msg); } else { ++fail; printf("  [FAIL] %s\n", msg); } } while (0)
        CHECK(pa.valid && pb.valid, "两帧探针都命中表面");
        CHECK(pa.x == pb.x && pa.y == pb.y, "同一表面点：像素坐标一致");
        CHECK(fabs(pa.camDepth - pb.camDepth) < 1e-6, "相机深度不变");
        CHECK(fabs(pa.zL - pb.zL) < 1e-6, "S 的光源空间深度 zL 不变");
        CHECK(pa.textured &&
              fabs(pa.texLinear.x - pb.texLinear.x) < 1e-9 &&
              fabs(pa.texLinear.y - pb.texLinear.y) < 1e-9 &&
              fabs(pa.texLinear.z - pb.texLinear.z) < 1e-9, "UV / 纹理采样不变");
        CHECK(fabs(pa.zS - pb.zS) > 0.5, "阴影图纹素深度 zS 变化（挡板深度 -> 承影面深度）");
        CHECK(pa.shadowed && !pb.shadowed, "遮挡判定翻转：A 被挡 / B 受光");
        CHECK(luma(pb.linearRGB) > luma(pa.linearRGB) + 0.05, "B 比 A 更亮（S 走出阴影）");

        /* ---- 第二点光源 L1：打开后画面变化（各表面都吃到它的漫反射/高光） ---- */
        g_pose = 0;
        renderFrame();
        std::vector<unsigned char> imgBase = g_color;
        g_lights[1].enabled = true;
        renderFrame();
        int dL1 = diffPixels(imgBase, g_color);
        printf("  L1 开启：diffPixels=%d\n", dL1);
        CHECK(dL1 > 2000, "第二点光源 L1 开启后画面变化");
        g_lights[1].enabled = false;
        renderFrame();

        /* ---- 天花板面光源：开关 / 强度减半 / 高度变化 ---- */
        Vec3 areaColor0 = g_area.color;
        double areaY0 = g_area.pos.y;
        g_area.enabled = false;
        renderFrame();
        std::vector<unsigned char> imgAreaOff = g_color;
        double mOff = meanLuma(g_color);
        g_area.enabled = true;
        g_area.color = areaColor0 * 0.5;
        renderFrame();
        double mHalf = meanLuma(g_color);
        g_area.color = areaColor0;
        renderFrame();
        std::vector<unsigned char> imgAreaOn = g_color;
        double mOn = meanLuma(g_color);
        int dArea = diffPixels(imgAreaOff, imgAreaOn);
        printf("  area on/off：diffPixels=%d  meanLuma off=%.3f half=%.3f on=%.3f\n", dArea, mOff, mHalf, mOn);
        CHECK(dArea > 2000, "天花板面光源开启后画面变化");
        CHECK(mOff < mHalf && mHalf < mOn, "面光源强度减半时画面变暗（明暗变化）");
        g_area.pos.y = 2.6;
        renderFrame();
        int dH = diffPixels(imgAreaOn, g_color);
        printf("  area height 4.6->2.6：diffPixels=%d\n", dH);
        CHECK(dH > 2000, "面光源高度变化后画面变化");
        g_area.pos.y = areaY0;
        renderFrame();
#undef CHECK
        printf("========== 汇总: %d pass, %d fail ==========\n", pass, fail);
        return fail == 0 ? 0 : 1;
    }

    printf("PBL 实验二：相机与灯光可见性（交互式光照与阴影 · 唐政宇）\n");
    printf("g 着色 Flat/Gouraud/Phong | t 纹理开关 | u 阴影开关 | o 彩色/分屏/仅光源深度图\n");
    printf("/ 挡板 A(挡光) <-> B(移开) | q w 光源方位角 | a d 光源高度 | e 光色 | l 打印探针\n");
    printf("9 第二点光源 L1 开/关 | k 切换当前控制的光源 L0/L1 | ; 天花板面光源 开/关 | [ ] 面光源光强 | ' 面光源高度\n");
    printf("O 保存光源深度图 shadowmap.ppm | s 保存当前画面 frame.ppm | r 复位 | h HUD | ESC 退出\n");
    fflush(stdout);

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(VIEW_W, VIEW_H);
    glutInitWindowPosition(80, 60);
    glutCreateWindow("PBL Experiment 2 - lighting & shadow (Tang Zhengyu)");
    glutDisplayFunc(display);
    glutKeyboardFunc(keyboard);
    glutMainLoop();
    return 0;
}

// GIIntegration.cpp —— “按一次 G，光追当前这一帧”的接入层实现。
//
// 这是整个工程里唯一 #include "GI.cpp" 的翻译单元；在 VS 里请把 GI.cpp 本身
// 设为“从生成中排除”，并且不要定义 GI_DEMO，避免重复定义和抢占入口。
//
// 分工：
//   GI.cpp        ：BVH、求交、直接光、一次回弹、菲涅耳、写 BMP（组内光追模块）
//   GIFrameData   ：四个模块的数据读取（陈凯宁 / 蒋征昂 / 唐政宇），纯数据
//   本文件        ：相机换算、按键节流、同步 / 异步调度、结果缓存、显示缓冲
//
// 相机只被读取、从不被改写，所以 GI 的机位和朝向就是按键时屏幕上的那一帧。

#ifndef NOMINMAX
#define NOMINMAX          // 必须在任何 <windows.h> 之前
#endif

#include "GI.cpp"

#include "GIFrameData.h"
#include "GIIntegration.h"

#include <chrono>
#include <cstdio>
#include <future>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------
// 纯数据 → gi 结构
// ---------------------------------------------------------------------------
namespace {

gi::Vec3 toVec(const ExhibitVec3& v) { return { v.x, v.y, v.z }; }

// 透视：把 gluPerspective(fovy, aspect, near, far) 换成光追的相机参数。
// 光追在相机局部 -Z 方向、距离 -d 的平面上取偏移，所以
//   d = -near，winY = near·tan(fovy/2)，winX = winY·aspect
// 与 GL 投影矩阵给出的画面完全一致，只是把像素中心从 NDC 换回屏幕坐标。
gi::CameraState toCameraState(const ExhibitCamera& c) {
    if (c.canvasWidth <= 0 || c.canvasHeight <= 0)
        throw std::runtime_error("相机画布尺寸无效：canvasWidth/canvasHeight 必须是当前 3D 画布的像素宽高");
    if (!(c.nearDist > 0) || !(c.farDist > c.nearDist))
        throw std::runtime_error("相机裁剪面无效：需要 0 < nearDist < farDist");

    gi::CameraState s;
    s.eye = toVec(c.eye);
    s.center = toVec(c.center);
    s.up = toVec(c.up);
    s.width = c.canvasWidth;
    s.height = c.canvasHeight;
    s.nearDist = c.nearDist;
    s.farDist = c.farDist;
    s.perspective = (c.projection == ExhibitCamera::Projection::Perspective);

    if (s.perspective) {
        double fov = c.fovYDeg > 0.0 ? c.fovYDeg : 45.0;
        fov = std::min(std::max(fov, 1.0), 179.0) * gi::PI / 180.0;
        const double aspect = c.aspect > 0.0 ? c.aspect : double(c.canvasWidth) / c.canvasHeight;
        s.winY = c.nearDist * std::tan(fov / 2);
        s.winX = s.winY * aspect;
        s.d = -c.nearDist;
    }
    else {
        s.winX = std::max(1e-6, c.orthoHalfW);
        s.winY = std::max(1e-6, c.orthoHalfH);
        s.d = -1.0;   // 正交投影不使用 d
    }

    if (c.viewportW > 0 && c.viewportH > 0) {
        // glViewport 原点在左下角，光追按左上角排像素，Y 需要翻转。
        s.viewportX = c.viewportX;
        s.viewportY = c.canvasHeight - c.viewportY - c.viewportH;
        s.viewportW = c.viewportW;
        s.viewportH = c.viewportH;
        s.viewportX = std::min(std::max(s.viewportX, 0), c.canvasWidth - 1);
        s.viewportY = std::min(std::max(s.viewportY, 0), c.canvasHeight - 1);
    }
    else {
        // 0 宽高：铺满整块画布。GL 本来就会把画面拉伸到整个视口，这里保持一致。
        s.viewportX = 0;
        s.viewportY = 0;
        s.viewportW = c.canvasWidth;
        s.viewportH = c.canvasHeight;
    }
    return s;
}

gi::Material toMaterial(const ExhibitMaterial& m) {
    gi::Material r;
    r.baseColor = toVec(m.baseColor);
    r.ka = m.ka;
    r.kd = m.kd;
    r.ks = m.ks;
    r.shininess = m.shininess;
    r.textureEnabled = m.textureEnabled;
    r.texture.width = m.texture.width;
    r.texture.height = m.texture.height;
    r.texture.pixels = m.texture.pixels;
    r.texture.sRGB = m.texture.sRGB;
    r.glass = m.glass;
    r.ior = m.ior;
    return r;
}

gi::Scene toScene(const std::vector<ExhibitMesh>& objects) {
    gi::Scene scene;
    scene.objects.reserve(objects.size());
    for (const ExhibitMesh& src : objects) {
        gi::Mesh mesh;
        mesh.objectID = src.objectID;
        mesh.materialID = src.materialID;
        mesh.vertices.reserve(src.vertices.size());
        for (const ExhibitVec3& v : src.vertices) mesh.vertices.push_back(toVec(v));
        mesh.faces = src.faces;                 // 顶点下标，顺序不变
        mesh.normals.reserve(src.normals.size());
        for (const ExhibitVec3& n : src.normals) mesh.normals.push_back(toVec(n));
        mesh.texCoords.reserve(src.texCoords.size());
        for (const std::array<double, 2>& t : src.texCoords) mesh.texCoords.push_back({ t[0], t[1] });
        scene.objects.push_back(std::move(mesh));
    }
    return scene;
}

gi::LightState toLightState(const ExhibitLight& l) {
    gi::LightState s;
    s.position = toVec(l.position);
    s.color = toVec(l.color);
    s.intensity = l.intensity;
    s.kc = l.kc;
    s.kl = l.kl;
    s.kq = l.kq;
    return s;
}

std::vector<gi::LightState> toLights(const std::vector<ExhibitLight>& lights) {
    std::vector<gi::LightState> out;
    out.reserve(lights.size());
    for (const ExhibitLight& l : lights) out.push_back(toLightState(l));
    return out;
}

gi::RayTraceConfig makeConfig() {
    const giui::Options& o = giui::options();
    gi::RayTraceConfig cfg;
    cfg.width = std::max(16, o.width);
    cfg.samples = std::max(0, o.samples);
    cfg.maxBounces = std::min(std::max(o.maxBounces, 0), 1);
    cfg.seed = o.seed;
    cfg.probeX = o.probeX;
    cfg.probeY = o.probeY;
    cfg.rightWallID = o.rightWallID;
    cfg.prefix = o.prefix;
    if (o.workers > 0) {
        cfg.workers = o.workers;
    }
    else {
        const unsigned cores = std::thread::hardware_concurrency();
        cfg.workers = int(std::min(std::max(cores, 1u), 8u));
    }
    return cfg;
}

} // namespace

// ---------------------------------------------------------------------------
// 组员接口适配：以下方法都只读快照，转成 gi 需要的类型
// ---------------------------------------------------------------------------
struct ExhibitSource {
    const ExhibitFrameData& data;

    gi::CameraState getCameraState() { return toCameraState(data.camera); }   // 陈凯宁
    gi::Scene getSceneSnapshot() { return toScene(data.objects); }            // 蒋征昂
    std::vector<gi::LightState> getLights() { return toLights(data.lights); } // 唐政宇，多光源

    gi::Material getMaterial(int id) {                                        // 唐政宇
        const auto it = data.materials.find(id);
        if (it == data.materials.end())
            throw std::runtime_error("材质编号 " + std::to_string(id) +
                " 不在快照里：检查 captureExhibitFrame() 的 materials 是否覆盖了所有 mesh.materialID");
        return toMaterial(it->second);
    }
};

// 与文档一致：一次按键 = captureFrame + startGI，等价于 gi::onGIKeyPressed。
gi::Result renderCurrentFrame(ExhibitSource& source) {
    return gi::onGIKeyPressed(source, makeConfig());
}

// ---------------------------------------------------------------------------
// 状态与调度
// ---------------------------------------------------------------------------
namespace {

using Clock = std::chrono::steady_clock;

giui::Options gOptions;

// 回调结束后仍可访问的结果（文档要求保存到 lastGI）。
gi::Result lastGI;
bool gHasResult = false;

// 已做 sRGB 编码的显示缓冲，给 glDrawPixels 直接用，避免每帧重复换算。
std::vector<unsigned char> gDirectRGB;
std::vector<unsigned char> gCombinedRGB;

std::string gError;
bool gRunning = false;
std::future<gi::Result> gFuture;
std::optional<gi::FrameSnapshot> gPending;   // 最多排队一帧，后来的按键覆盖它
Clock::time_point gStartTime;
double gSeconds = 0.0;
std::array<bool, 256> gHeld{};

void buildDisplayBuffers(const gi::Result& r) {
    const size_t count = size_t(r.width) * size_t(r.height);
    gDirectRGB.resize(count * 3);
    gCombinedRGB.resize(count * 3);
    for (size_t i = 0; i < count; ++i) {
        const gi::Vec3& a = r.direct[i];
        const gi::Vec3& b = r.combined[i];
        gDirectRGB[3 * i + 0] = gi::displayByte(a.x);
        gDirectRGB[3 * i + 1] = gi::displayByte(a.y);
        gDirectRGB[3 * i + 2] = gi::displayByte(a.z);
        gCombinedRGB[3 * i + 0] = gi::displayByte(b.x);
        gCombinedRGB[3 * i + 1] = gi::displayByte(b.y);
        gCombinedRGB[3 * i + 2] = gi::displayByte(b.z);
    }
}

void reportResult(const gi::Result& r) {
    std::cout << "GI " << r.width << "x" << r.height << " in " << gSeconds << " s";
    if (r.face < 0) {
        std::cout << " | probe pixel (" << r.x << ", " << r.y << ") hit nothing\n";
        return;
    }
    std::cout << " | probe (" << r.x << ", " << r.y << ") object=" << r.objectID
        << " face=" << r.face << '\n'
        << "    P=" << r.P << " N=" << r.normal << '\n'
        << "    direct=" << r.direct[size_t(r.y) * r.width + r.x]
        << " indirect=" << r.indirect << '\n';
}

void startFrame(gi::FrameSnapshot frame) {
    gRunning = true;
    gStartTime = Clock::now();
    gError.clear();
    gFuture = std::async(std::launch::async, [f = std::move(frame)]() { return gi::startGI(f); });
}

// 采集结果的基本校验。灯和几何都是必需的，缺了就在这里给出可读提示，
// 而不是等 GI 内部抛英文异常。
void checkData(const ExhibitFrameData& data) {
    if (!data.valid || data.objects.empty())
        throw std::runtime_error("展厅数据为空：captureExhibitFrame() 返回的 objects 为空或 valid 未置 true");
    if (data.lights.empty())
        throw std::runtime_error("展厅没有点光源：captureExhibitFrame() 返回的 lights 为空");
}

// 从当前显示帧采集快照。主线程调用，采集完就不再碰展厅状态。
gi::FrameSnapshot captureSnapshot() {
    ExhibitFrameData data = captureExhibitFrame();
    checkData(data);
    ExhibitSource source{ data };
    return gi::captureFrame(source, makeConfig());
}

void trigger() {
    try {
        if (!gOptions.asynchronous) {
            // 同步：按键线程直接算完，期间不能漫游（与文档给的回调写法一致）。
            ExhibitFrameData data = captureExhibitFrame();
            checkData(data);
            ExhibitSource source{ data };
            gRunning = true;
            gStartTime = Clock::now();
            lastGI = renderCurrentFrame(source);
            gSeconds = std::chrono::duration<double>(Clock::now() - gStartTime).count();
            gRunning = false;
            gHasResult = true;
            buildDisplayBuffers(lastGI);
            reportResult(lastGI);
            return;
        }

        // 异步：先把当前帧按值取出来，再交给工作线程；主线程继续漫游。
        gi::FrameSnapshot frame = captureSnapshot();
        if (gRunning) {
            gPending = std::move(frame);   // 只保留最新一次按键
            return;
        }
        startFrame(std::move(frame));
    }
    catch (const std::exception& e) {
        gRunning = false;
        gError = e.what();
        std::cerr << "GI failed: " << e.what() << '\n';
    }
}

unsigned char keySlot(unsigned char key) {
    return key >= 'A' && key <= 'Z' ? static_cast<unsigned char>(key - 'A' + 'a') : key;
}

} // namespace

// ---------------------------------------------------------------------------
// 对外接口
// ---------------------------------------------------------------------------
namespace giui {

void configure(const Options& o) { gOptions = o; }
const Options& options() { return gOptions; }

bool keyDown(unsigned char key, bool autoRepeat) {
    if (keySlot(key) != 'g') return false;
    if (autoRepeat) return true;         // 长按重复：吞掉，不触发
    const unsigned char slot = keySlot(key);
    if (gHeld[slot]) return true;        // 已按下还没抬起，忽略
    gHeld[slot] = true;
    trigger();
    return true;
}

void keyUp(unsigned char key) {
    if (keySlot(key) != 'g') return;
    gHeld[keySlot(key)] = false;
}

void resetKeyLatch() { gHeld.fill(false); }

void poll() {
    if (!gRunning) return;
    if (gFuture.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;

    gRunning = false;
    try {
        lastGI = gFuture.get();
        gSeconds = std::chrono::duration<double>(Clock::now() - gStartTime).count();
        gHasResult = true;
        gError.clear();
        buildDisplayBuffers(lastGI);
        reportResult(lastGI);
    }
    catch (const std::exception& e) {
        gError = e.what();
        std::cerr << "GI failed: " << e.what() << '\n';
    }

    if (gPending) {
        gi::FrameSnapshot next = std::move(*gPending);
        gPending.reset();
        startFrame(std::move(next));
    }
}

bool busy() { return gRunning || gPending.has_value(); }
bool hasResult() { return gHasResult; }

std::string status() {
    char buf[320];
    if (!gError.empty()) {
        std::snprintf(buf, sizeof buf, "GI failed: %s", gError.c_str());
        return buf;
    }
    if (gRunning) {
        const double t = std::chrono::duration<double>(Clock::now() - gStartTime).count();
        std::snprintf(buf, sizeof buf, "GI %.1f s%s", t, gPending ? " (1 frame queued)" : "");
        return buf;
    }
    if (gHasResult)
        std::snprintf(buf, sizeof buf, "GI %dx%d in %.2f s", lastGI.width, lastGI.height, gSeconds);
    else
        std::snprintf(buf, sizeof buf, "press G to ray trace this frame");
    return buf;
}

std::string error() { return gError; }

int resultWidth() { return gHasResult ? lastGI.width : 0; }
int resultHeight() { return gHasResult ? lastGI.height : 0; }
const unsigned char* directRGB() { return gHasResult && !gDirectRGB.empty() ? gDirectRGB.data() : nullptr; }
const unsigned char* combinedRGB() { return gHasResult && !gCombinedRGB.empty() ? gCombinedRGB.data() : nullptr; }

void releaseResult() {
    gHasResult = false;
    lastGI = gi::Result{};
    std::vector<unsigned char>().swap(gDirectRGB);
    std::vector<unsigned char>().swap(gCombinedRGB);
}

} // namespace giui
//（注：内容由AI生成）

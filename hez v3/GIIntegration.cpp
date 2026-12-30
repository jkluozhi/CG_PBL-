// GIIntegration.cpp —— “按一次 G，光追当前这一帧”的接入层实现。
//
// 这是整个工程里唯一 #include "GI.cpp" 的翻译单元；在 VS 里请把 GI.cpp 本身
// 设为“从生成中排除”，并且不要定义 GI_DEMO，避免重复定义和抢占入口。
//
// 分工（本文件只动接入层，GI.cpp 保持原样）：
//   GI.cpp        ：BVH、求交、单灯直接光、一次回弹、菲涅耳、写 BMP（组内光追模块）
//   GIFrameData   ：四个模块的数据读取（陈凯宁 / 蒋征昂 / 唐政宇），纯数据
//   本文件        ：相机换算、多灯合成、按键节流、同步 / 异步调度、显示缓冲
//
// 多灯怎么做到不改 GI.cpp：模块的 computeDirect 只认 frame.light 一盏灯，
// 逐灯渲染再相加与“一次算所有灯”在数学上等价（直接光、镜面、间接光都按灯线性，
// 且同一像素的采样方向只由 seed 和像素编号决定），所以这里逐灯调用 startGI 后累加。
// 面光源同样在接入层展开成 m×m 个点光源样本，再走上面这条路径。

#ifndef NOMINMAX
#define NOMINMAX          // 必须在任何 <windows.h> 之前
#endif

#include "GI.cpp"

#include "GIFrameData.h"
#include "GIIntegration.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------
// 纯数据 → gi 结构
// ---------------------------------------------------------------------------
namespace {

using Clock = std::chrono::steady_clock;

giui::Options gOptions;

// 逐灯渲染的进度，主线程读 status() 时用。
std::atomic<int> gLightsDone{ 0 }, gLightsTotal{ 0 };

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

// 面光源 → m×m 个点光源样本。总强度 = radiance × 面积，平均分摊到每个样本，
// 位置取样本中心（确定性分层网格，同一帧每次按键结果完全一致）。
// 这是蒙特卡洛近似：不做灯面余弦的逐点校正，samples 越大阴影边缘越接近真实面光源。
std::vector<gi::LightState> expandAreaLight(const ExhibitAreaLight& a) {
    std::vector<gi::LightState> out;
    if (!(a.radiance > 0.0)) return out;      // radiance = 0 视为这盏灯关掉

    const gi::Vec3 u = toVec(a.halfU), v = toVec(a.halfV);
    const double area = 4.0 * std::sqrt(gi::dot(gi::cross(u, v), gi::cross(u, v)));
    if (!(area > 1e-12))
        throw std::runtime_error("面光源面积退化：halfU / halfV 不能为 0，也不能互相平行");

    const int m = std::min(std::max(int(std::lround(std::sqrt(double(std::max(1, a.samples))))), 1), 8);
    const int count = m * m;
    const double perSample = a.radiance * area / count;   // 每个样本的强度

    out.reserve(size_t(count));
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < m; ++j) {
            gi::LightState l;
            const double su = (i + 0.5) * 2.0 / m - 1.0;
            const double sv = (j + 0.5) * 2.0 / m - 1.0;
            l.position = toVec(a.center) + u * su + v * sv;
            l.color = toVec(a.color);
            l.intensity = perSample;
            l.kc = a.kc;
            l.kl = a.kl;
            l.kq = a.kq;
            out.push_back(l);
        }
    }
    return out;
}

std::vector<gi::LightState> expandLights(const ExhibitFrameData& data) {
    std::vector<gi::LightState> out;
    for (const ExhibitLight& l : data.lights) out.push_back(toLightState(l));
    for (const ExhibitAreaLight& a : data.areaLights) {
        std::vector<gi::LightState> part = expandAreaLight(a);
        out.insert(out.end(), part.begin(), part.end());
    }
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

// 逐灯渲染再累加：模块的单灯接口不变，多灯完全由这里合成。
gi::Result renderLights(const gi::FrameSnapshot& snapshot, const std::vector<gi::LightState>& lights) {
    if (lights.empty())
        throw std::runtime_error("没有灯：点光源和面光源都是空的");
    if (int(lights.size()) > std::max(1, gOptions.maxLights))
        throw std::runtime_error("展开后有 " + std::to_string(lights.size()) + " 盏灯，超过 maxLights="
            + std::to_string(gOptions.maxLights) + "；把面光源 samples 调小或减少灯数");

    gi::FrameSnapshot work = snapshot;          // 只拷贝一次；后面只改 light 字段
    const std::string prefix = work.config.prefix;
    const gi::Vec3 background = work.config.background;
    work.config.prefix.clear();                 // 逐灯阶段不写文件，最后合并写一次

    gi::Result merged;
    gLightsTotal.store(int(lights.size()));
    gLightsDone.store(0);

    for (size_t i = 0; i < lights.size(); ++i) {
        work.light = lights[i];
        // 背景只在第一盏灯里保留一份，否则每盏灯都加一遍会叠成 N 倍。
        work.config.background = (i == 0) ? background : gi::Vec3{};

        gi::Result part = gi::startGI(work);
        if (i == 0) {
            merged.width = part.width;
            merged.height = part.height;
            merged.direct.assign(size_t(part.width) * part.height, gi::Vec3{});
            merged.combined.assign(size_t(part.width) * part.height, gi::Vec3{});
            merged.x = part.x;
            merged.y = part.y;
        }
        for (size_t k = 0; k < merged.direct.size(); ++k) {
            merged.direct[k] = merged.direct[k] + part.direct[k];
            merged.combined[k] = merged.combined[k] + part.combined[k];
        }
        merged.indirect = merged.indirect + part.indirect;
        // 探针信息取第一盏真正照到它的灯；日志里那条回弹路径同理。
        if (merged.face < 0 && part.face >= 0) {
            merged.face = part.face;
            merged.objectID = part.objectID;
            merged.P = part.P;
            merged.normal = part.normal;
        }
        if (merged.path.sample < 0 && part.path.sample >= 0) merged.path = part.path;

        gLightsDone.store(int(i) + 1);
    }

    // 写文件：BMP 与日志沿用模块自己的格式，末尾补一行总灯数，方便和组员对照。
    if (!prefix.empty()) {
        work.light = lights.front();
        work.config.background = background;
        work.config.prefix = prefix;
        gi::saveResults(work, merged);
        std::ofstream log(prefix + "_P.txt", std::ios::app);
        log << "lights_total=" << lights.size() << '\n';
    }
    return merged;
}

// 采集结果的基本校验：几何和灯都是必需的，缺了在这里给出可读提示，
// 而不是等光追内部抛异常。
void checkData(const ExhibitFrameData& data) {
    if (!data.valid || data.objects.empty())
        throw std::runtime_error("展厅数据为空：captureExhibitFrame() 的 objects 为空或 valid 没置 true");
    if (data.lights.empty() && data.areaLights.empty())
        throw std::runtime_error("展厅没有灯：点光源和面光源都是空的");
}

} // namespace

// ---------------------------------------------------------------------------
// 组员接口适配：四个方法只读快照，转成 GI.cpp 约定的类型
// ---------------------------------------------------------------------------
struct ExhibitSource {
    const ExhibitFrameData& data;

    gi::CameraState getCameraState() { return toCameraState(data.camera); }   // 陈凯宁
    gi::Scene getSceneSnapshot() { return toScene(data.objects); }            // 蒋征昂

    // GI.cpp 的接口只收一盏灯；真正的多灯由 renderCurrentFrame 逐灯合成。
    gi::LightState getLightState() {                                          // 唐政宇
        if (!data.lights.empty()) return toLightState(data.lights.front());
        if (!data.areaLights.empty()) {
            std::vector<gi::LightState> s = expandAreaLight(data.areaLights.front());
            if (!s.empty()) return s.front();
        }
        throw std::runtime_error("展厅没有灯：点光源和面光源都是空的");
    }

    gi::Material getMaterial(int id) {                                        // 唐政宇
        const auto it = data.materials.find(id);
        if (it == data.materials.end())
            throw std::runtime_error("材质编号 " + std::to_string(id) +
                " 不在快照里：检查 captureExhibitFrame() 的 materials 是否覆盖了所有 mesh.materialID");
        return toMaterial(it->second);
    }
};

// 一次按键 = 采集当前帧（含全部灯）+ 逐灯合成。
gi::Result renderCurrentFrame(ExhibitSource& source) {
    gi::FrameSnapshot frame = gi::captureFrame(source, makeConfig());
    return renderLights(frame, expandLights(source.data));
}

// ---------------------------------------------------------------------------
// 状态与调度
// ---------------------------------------------------------------------------
namespace {

// 回调结束后仍可访问的结果（文档要求保存到 lastGI）。
gi::Result lastGI;
bool gHasResult = false;
int gLastLightCount = 0;

// 已做 sRGB 编码的显示缓冲，给 glDrawPixels 直接用，避免每帧重复换算。
std::vector<unsigned char> gDirectRGB;
std::vector<unsigned char> gCombinedRGB;

std::string gError;
bool gRunning = false;
std::future<gi::Result> gFuture;
Clock::time_point gStartTime;
double gSeconds = 0.0;
std::array<bool, 256> gHeld{};

struct GIJob {
    gi::FrameSnapshot frame;
    std::vector<gi::LightState> lights;
};
std::optional<GIJob> gPending;   // 最多排队一帧，后来的按键覆盖它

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
    std::cout << "GI " << r.width << "x" << r.height << " in " << gSeconds << " s, "
        << gLastLightCount << " lights";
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

void startJob(GIJob job) {
    gRunning = true;
    gStartTime = Clock::now();
    gError.clear();
    gFuture = std::async(std::launch::async, [j = std::move(job)]() {
        return renderLights(j.frame, j.lights);
        });
}

// 当前显示帧 → 快照 + 全部灯。主线程调用，采集完就不再碰展厅状态。
GIJob captureJob() {
    ExhibitFrameData data = captureExhibitFrame();
    checkData(data);
    ExhibitSource source{ data };
    GIJob job;
    job.frame = gi::captureFrame(source, makeConfig());
    job.lights = expandLights(data);
    return job;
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
            gLastLightCount = int(expandLights(data).size());
            buildDisplayBuffers(lastGI);
            reportResult(lastGI);
            return;
        }

        // 异步：先把当前帧和灯表按值取出来，再交给工作线程；主线程继续漫游。
        GIJob job = captureJob();
        if (gRunning) {
            gPending = std::move(job);   // 只保留最新一次按键
            return;
        }
        startJob(std::move(job));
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
    if (gHeld[slot]) return true;        // 已经按下还没抬起，忽略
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
        gLastLightCount = gLightsTotal.load();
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
        GIJob next = std::move(*gPending);
        gPending.reset();
        startJob(std::move(next));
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
        const int done = gLightsDone.load(), total = gLightsTotal.load();
        if (total > 1)
            std::snprintf(buf, sizeof buf, "GI %d/%d lights %.1f s%s", done, total, t,
                gPending ? " (1 frame queued)" : "");
        else
            std::snprintf(buf, sizeof buf, "GI %.1f s%s", t, gPending ? " (1 frame queued)" : "");
        return buf;
    }
    if (gHasResult)
        std::snprintf(buf, sizeof buf, "GI %dx%d, %d lights, %.2f s",
            lastGI.width, lastGI.height, gLastLightCount, gSeconds);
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

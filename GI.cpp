// 迷你三维展厅：同机位 CPU 光线追踪（C++17）
// 阅读顺序：先看文件末尾的 startGI，再按编号回看对应函数。
// 接入：在主程序的一个 .cpp 中包含本文件，或将接口声明移入公共头文件。
// 独立演示：在 VS 的 x64 Native Tools 命令提示符中运行
// cl /nologo /std:c++17 /utf-8 /EHsc /O2 /DGI_DEMO GI.cpp
// GI.exe 打开对照窗口，GI.exe --no-window 仅运行自测并输出文件。
// 不定义 GI_DEMO 时没有 main，不会抢占小组程序入口。所有计算均在 CPU 上完成。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <thread>
#include <utility>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <filesystem>
#include <functional>
#include <locale>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace gi {

constexpr double PI = 3.14159265358979323846;
constexpr double INF = std::numeric_limits<double>::infinity();

struct Vec2 { double u = 0, v = 0; };
struct Vec3 { double x = 0, y = 0, z = 0; };

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
Vec3 operator-(Vec3 v) { return {-v.x,-v.y,-v.z}; }
Vec3 operator*(Vec3 a, double k) { return {a.x*k,a.y*k,a.z*k}; }
// 颜色逐通道相乘，方向向量的点积单独用 dot。
Vec3 operator*(Vec3 a, Vec3 b) { return {a.x*b.x,a.y*b.y,a.z*b.z}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
Vec3 unit(Vec3 v) {
    double len = std::sqrt(dot(v,v));
    return len > 1e-12 ? v*(1/len) : Vec3{};
}
double axisValue(Vec3 v, int axis) { return axis==0 ? v.x : axis==1 ? v.y : v.z; }

// 0. 按键时的输入快照。数组按值持有，组员若使用裸指针，应在采集时复制。
// 相机：右手系，朝相机局部 -Z 看。d 是负的平面坐标，近远距离是正值。
struct CameraState {
    Vec3 eye{0,1,10}, center{0,0,0}, up{0,1,0};
    bool perspective = true;
    double d = -2, winX = 4, winY = 3;  // 投影平面的半宽、半高
    double nearDist = 2, farDist = 1000;
    int width = 800, height = 600;      // 当前画布大小
    // 左上角为原点。宽高均为 0 时，自动等比居中，保留窗口留白。
    int viewportX = 0, viewportY = 0, viewportW = 0, viewportH = 0;
};

struct Mesh {
    int objectID = -1, materialID = -1;
    std::vector<Vec3> vertices;    // 已完成模型变换的世界坐标
    std::vector<int> faces;        // 每三个下标组成一个三角形，编号从 0 开始
    std::vector<Vec3> normals;     // 世界空间单位法线，按顶点存储，缺省用几何法线
    std::vector<Vec2> texCoords;   // 每个面角一份 UV，与 faces 等长，允许为空
};
struct Scene { std::vector<Mesh> objects; };
struct Texture {
    int width = 0, height = 0;
    std::vector<unsigned char> pixels;  // RGB8，从上到下逐行排列，由组员提供解码结果
    bool clampV = false; // 唐政宇的采样器在纵向平铺后钳制边界纹素
    bool sRGB = true;
};
// 旧接口传入标量时，将其复制到三个通道，保留 hez 的赋值方式。
struct RgbCoefficient : Vec3 {
    RgbCoefficient(double gray) : Vec3{gray,gray,gray} {}
    RgbCoefficient(double r,double g,double b) : Vec3{r,g,b} {}
    RgbCoefficient(Vec3 v) : Vec3(v) {}
};
enum class MaterialType { Diffuse, Phong, Mirror, Dielectric };
struct Material {
    Vec3 baseColor{1,1,1};  // 纯色材质采用线性 RGB
    RgbCoefficient ka{0};
    RgbCoefficient kd{0.7}, ks{0.1};  // 线性 RGB，逐通道调制漫反射与镜面高光
    double shininess = 32;
    Texture texture;
    bool textureEnabled = false;
    // 玻璃使用封闭网格，外部为空气。普通材质保持原有着色流程。
    double ior = 1.5;
    double opacity = 1;
    MaterialType type = MaterialType::Phong; // 未指定 illum 时使用普通 Phong 材质
    bool recursive() const {
        return type==MaterialType::Mirror || type==MaterialType::Dielectric;
    }
};
// 组内约定的 MTL 子集。一个 OBJ 的所有 mtllib 路径一起传入，按 newmtl 名称查找。
// 例：auto lib = gi::loadMtlFiles({"default.mtl","glass.mtl"});
//     frame.materials[mesh.materialID] = lib.at("Glass"); // 名称取自 OBJ 的 usemtl
// 文件只在装载模型时读取一次。相同名称在不同 OBJ 中可使用各自独立的库。
using MtlLibrary = std::map<std::string,Material>;
using TextureLoader = std::function<Texture(const std::filesystem::path&)>;

MtlLibrary loadMtlFiles(const std::vector<std::filesystem::path>& files,
                        const TextureLoader& loadTexture = {}) {
    MtlLibrary library;
    for (const auto& file : files) {
        std::ifstream input(file);
        if (!input) throw std::runtime_error("Cannot open MTL: "+file.u8string());
        Material* current = nullptr;
        std::string line;
        int number = 0;
        while (std::getline(input,line)) {
            ++number;
            if (number==1 && line.compare(0,3,"\xEF\xBB\xBF")==0) line.erase(0,3);
            line = line.substr(0,line.find('#'));
            std::istringstream row(line);
            row.imbue(std::locale::classic());
            std::string key;
            if (!(row>>key)) continue;
            auto error = [&](const std::string& msg) {
                return std::runtime_error(file.u8string()+":"+std::to_string(number)+" "+key+" "+msg);
            };
            auto rest = [&]() {
                std::string s;
                std::getline(row>>std::ws,s);
                s.erase(s.find_last_not_of(" \t\r")+1);
                if (s.size()>=2 && s.front()=='"' && s.back()=='"') s=s.substr(1,s.size()-2);
                if (s.empty()) throw error("missing name or path");
                return s;
            };
            if (key=="newmtl") {
                std::string name=rest();
                auto entry=library.try_emplace(name);
                if (!entry.second) throw error("duplicate material: "+name);
                current=&entry.first->second;
                continue;
            }
            if (!current) throw error("expected newmtl first");
            auto scalar = [&]() {
                double x;
                if (!(row>>x) || !std::isfinite(x)) throw error("expected finite number");
                return x;
            };
            auto color = [&]() {
                Vec3 c{scalar(),scalar(),scalar()};
                if (c.x<0 || c.y<0 || c.z<0) throw error("negative RGB");
                return c;
            };
            auto& m=*current;
            if (key=="Ka") m.ka=color(); // 仅保存，GI 不叠加常量环境光
            else if (key=="Kd") m.kd=color();
            else if (key=="Ks") m.ks=color();
            else if (key=="Ns") {
                m.shininess=scalar();
                if (m.shininess<0) throw error("negative exponent");
            } else if (key=="Ni") {
                m.ior=scalar();
                if (m.ior<=0) throw error("IOR must be positive");
            } else if (key=="d" || key=="Tr") {
                double value=scalar();
                if (value<0 || value>1) throw error("expected [0,1]");
                m.opacity=key=="d" ? value : 1-value; // 不用 d 代替菲涅耳能量比
            } else if (key=="illum") {
                int mode;
                if (!(row>>mode)) throw error("expected illumination model");
                switch (mode) {
                case 1: m.type=MaterialType::Diffuse; break;
                case 2: m.type=MaterialType::Phong; break;
                case 3: m.type=MaterialType::Mirror; break;
                case 7: m.type=MaterialType::Dielectric; break;
                default: throw error("supported values: 1, 2, 3, 7");
                }
            } else if (key=="map_Kd") {
                auto name=rest();
                if (name.front()=='-') throw error("map options unsupported");
                auto path=(file.parent_path()/std::filesystem::u8path(name)).lexically_normal();
                if (!loadTexture) throw error("provide RGB8 texture loader for "+name);
                m.texture=loadTexture(path);
                if (m.texture.pixels.empty()) throw error("empty texture: "+name);
                m.textureEnabled=true;
                continue;
            } else continue; // 跳过本项目没有使用的其他 MTL 指令
            std::string extra;
            if (row>>extra) throw error("unexpected parameter: "+extra);
        }
        if (input.bad()) throw std::runtime_error("Cannot read MTL: "+file.u8string());
    }
    return library;
}

struct LightState {
    Vec3 position{3,3,4}, color{1,1,1};
    double intensity = 1;
    bool enabled = true;
    double kc = 1, kl = 0, kq = 0;  // 默认不衰减，与课程实验一致
};
struct AreaLightState {
    Vec3 position{}, color{1,1,1}; // 水平矩形，color 已含总强度
    double halfX=1, halfZ=1;
    int N=3;
    bool enabled=true;
};
struct RayTraceConfig {
    int width = 320;  // 输出高度按原画布比例推算，800×600 对应 320×240
    int samples = 32, maxBounces = 1;
    std::uint32_t seed = 12345;
    double epsilon = 0.0001;
    bool enableGI = true;
    int workers = 1; // 在调试器里可设为 1，逐行跟踪像素
    int maxSpecularDepth = 8; // 玻璃界面次数，与漫反射回弹次数分开计数
    Vec3 background{0.45,0.62,0.74}; // 相机及玻璃视线未命中的背景
    int probeX = -1, probeY = -1;    // 观察像素 P，默认画面中心
    int rightWallID = -1;            // 实验三填入绿墙物体编号，记录经过右墙的路径
    std::string prefix = "GI";       // 每次输出使用此前缀，改色前后请用不同前缀
};
struct FrameSnapshot {
    CameraState camera;
    Scene scene;
    LightState light; // 兼容旧的单灯快照
    std::map<int,Material> materials; // 用材质编号查找，不要求编号连续
    RayTraceConfig config;
    // 显式灯组替代旧单灯。空灯组也合法（所有灯关闭）。
    std::vector<LightState> lights;
    std::vector<AreaLightState> areaLights;
    bool useLightList=false, shadows=true;
    bool hasLightList() const { return useLightList || !lights.empty() || !areaLights.empty(); }
};

// 组装快照时对每个 OBJ 调用一次。files 是已相对 OBJ 目录解析的 mtllib 路径。
// names 将 Mesh::materialID 对应到 usemtl 名称；同一帧不同材质须使用不同编号。
// 示例（左侧正方形 materialID=1，右侧玻璃片 materialID=2）：
// gi::bindMtlFiles(frame, {dir/"default.mtl", dir/"glass.mtl"}, {{1,"Default"},{2,"Glass"}});
// auto result = gi::startGI(frame);  // 所有材质准备好以后再启动渲染
void bindMtlFiles(FrameSnapshot& frame,const std::vector<std::filesystem::path>& files,
                  const std::map<int,std::string>& names,const TextureLoader& loadTexture = {}) {
    auto library=loadMtlFiles(files,loadTexture);
    // 先检查所有名称，以免 usemtl 拼错时只更新了部分快照。
    for (const auto& entry : names) {
        if (!library.count(entry.second))
            throw std::invalid_argument("Unknown usemtl: "+entry.second);
    }
    for (const auto& entry : names)
        frame.materials.insert_or_assign(entry.first,library.at(entry.second));
}

struct Ray { Vec3 origin, direction; };
struct HitRecord {
    int mesh = -1, face = -1;   // mesh 是数组下标，输出日志时再转为 objectID
    double t = INF, u = 0, v = 0;
};

// 1. BVH 建树。只重新排列三角形引用，原始面号和面角 UV 保持不变。
struct FaceRef { int mesh, face; Vec3 center; };
struct Box {
    Vec3 lo{INF,INF,INF}, hi{-INF,-INF,-INF};
    void expand(Vec3 p) {
        lo = {std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
        hi = {std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
    }
    // 每个轴限定一段 t 区间。三段与射线有效范围没有交集时可以跳过整棵子树。
    bool intersects(const Ray& ray, double nearT, double farT) const {
        for (int k=0; k<3; ++k) {
            double o = axisValue(ray.origin,k), d = axisValue(ray.direction,k);
            double a = axisValue(lo,k), b = axisValue(hi,k);
            if (std::abs(d)<1e-14) {
                if (o<a || o>b) return false;
                continue;
            }
            double t0 = (a-o)/d, t1 = (b-o)/d;
            if (t0>t1) std::swap(t0,t1);
            nearT = std::max(nearT,t0);
            farT = std::min(farT,t1);
            if (nearT>farT) return false;
        }
        return true;
    }
};
struct Node {
    Box box;
    int first = 0, count = 0, left = -1, right = -1;
};

class BVH {
    const Scene& scene;
    std::vector<FaceRef> refs;
    std::vector<Node> nodes;

    int buildNode(int first, int end) {
        Node node;
        for (int i=first; i<end; ++i) {
            const FaceRef& f = refs[i];
            const Mesh& m = scene.objects[f.mesh];
            for (int k=0; k<3; ++k)
                node.box.expand(m.vertices[m.faces[3*f.face+k]]);
        }
        int id = int(nodes.size());
        nodes.emplace_back();  // 先保留编号。递归可能使 vector 重新分配内存。
        if (end-first<=6) {
            node.first = first;
            node.count = end-first;
        } else {
            Vec3 size = node.box.hi-node.box.lo;
            int axis = size.x>size.y ? 0 : 1;
            if (size.z>axisValue(size,axis)) axis = 2;
            int mid = first+(end-first)/2;
            std::nth_element(refs.begin()+first,refs.begin()+mid,refs.begin()+end,
                [axis](const FaceRef& a,const FaceRef& b) {
                    return axisValue(a.center,axis)<axisValue(b.center,axis);
                });
            node.left = buildNode(first,mid);
            node.right = buildNode(mid,end);
        }
        nodes[id] = node;
        return id;
    }

    // 4. Möller–Trumbore 求交：解 O+tD = A+u(B-A)+v(C-A)。
    // u、v 是 B、C 的重心权重，和贴图坐标不是同一个量。
    bool intersectTriangle(const FaceRef& f, const Ray& ray, double tMin, HitRecord& hit) const {
        const Mesh& m = scene.objects[f.mesh];
        const int* idx = m.faces.data()+3*f.face;
        Vec3 A = m.vertices[idx[0]];
        Vec3 e1 = m.vertices[idx[1]]-A, e2 = m.vertices[idx[2]]-A;
        Vec3 p = cross(ray.direction,e2);
        double det = dot(e1,p);
        if (std::abs(det)<1e-12) return false;
        Vec3 s = ray.origin-A;
        double u = dot(s,p)/det;
        if (u<0 || u>1) return false;
        Vec3 q = cross(s,e1);
        double v = dot(ray.direction,q)/det;
        if (v<0 || u+v>1) return false;
        double t = dot(e2,q)/det;
        if (t<tMin || t>=hit.t) return false;
        hit = {f.mesh,f.face,t,u,v};
        return true;
    }

    bool traverse(int id, const Ray& ray, double tMin, HitRecord& hit, bool any) const {
        const Node& n = nodes[id];
        if (!n.box.intersects(ray,tMin,hit.t)) return false;
        if (n.count==0) {
            bool left = traverse(n.left,ray,tMin,hit,any);
            if (any && left) return true;
            bool right = traverse(n.right,ray,tMin,hit,any);
            return left || right;
        }
        bool found = false;
        for (int i=n.first; i<n.first+n.count; ++i) {
            if (!intersectTriangle(refs[i],ray,tMin,hit)) continue;
            if (any) return true;
            found = true;
        }
        return found;
    }

public:
    explicit BVH(const Scene& s) : scene(s) {
        for (int i=0; i<int(scene.objects.size()); ++i) {
            const Mesh& m = scene.objects[i];
            if (m.faces.size()%3 || (!m.normals.empty() && m.normals.size()!=m.vertices.size()) ||
                (!m.texCoords.empty() && m.texCoords.size()!=m.faces.size()))
                throw std::invalid_argument("Invalid triangle/normal/UV counts");
            for (int index : m.faces)
                if (index<0 || index>=int(m.vertices.size()))
                    throw std::invalid_argument("Invalid vertex index");
            for (int f=0; f<int(m.faces.size()/3); ++f) {
                const int* idx = m.faces.data()+3*f;
                Vec3 center = (m.vertices[idx[0]]+m.vertices[idx[1]]+m.vertices[idx[2]])*(1.0/3);
                refs.push_back({i,f,center});
            }
        }
        if (!refs.empty()) buildNode(0,int(refs.size()));
    }

    // 主射线、回弹射线找最近交点。阴影射线只关心灯前是否存在任意遮挡。
    bool intersect(const Ray& ray, double tMin, double tMax, HitRecord& hit, bool any=false) const {
        hit = {};
        hit.t = tMax;
        return !nodes.empty() && tMin<tMax && traverse(0,ray,tMin,hit,any);
    }
};

// 2、3. 每帧只建立一次相机坐标系。像素 (0,0) 在左上角，经过像素中心采样。
struct PrimaryRay { Ray ray; double tMin, tMax; };
struct Camera {
    CameraState c;
    Vec3 forward, right, up;
    int width, height;
    double x0, y0, vw, vh;

    Camera(const CameraState& state, int outputWidth) : c(state), width(outputWidth) {
        if (width<=0 || c.width<=0 || c.height<=0 || c.winX<=0 || c.winY<=0 ||
            c.nearDist<=0 || c.farDist<=c.nearDist || (c.perspective && c.d>=0))
            throw std::invalid_argument("Invalid camera parameters");
        height = std::max(1,int(std::round(double(width)*c.height/c.width)));
        forward = unit(c.center-c.eye);
        right = unit(cross(forward,c.up));
        up = cross(right,forward);
        if (dot(right,right)<0.5) throw std::invalid_argument("Degenerate camera basis");

        if (c.viewportW==0 && c.viewportH==0) {
            double scale = std::min(width/(2*c.winX),height/(2*c.winY));
            vw = 2*c.winX*scale; vh = 2*c.winY*scale;
            x0 = (width-vw)/2; y0 = (height-vh)/2;
        } else {
            if (c.viewportW<=0 || c.viewportH<=0) throw std::invalid_argument("Invalid viewport");
            double sx = double(width)/c.width, sy = double(height)/c.height;
            x0 = c.viewportX*sx; y0 = c.viewportY*sy;
            vw = c.viewportW*sx; vh = c.viewportH*sy;
        }
    }

    bool generatePrimaryRay(int x, int y, PrimaryRay& primary) const {
        double u = (x+0.5-x0)/vw, v = (y+0.5-y0)/vh;
        if (u<0 || u>=1 || v<0 || v>=1) return false; // 视口外留白
        Vec3 offset = right*((2*u-1)*c.winX) + up*((1-2*v)*c.winY);
        if (c.perspective) primary.ray = {c.eye,unit(forward*(-c.d)+offset)};
        else primary.ray = {c.eye+offset,forward};
        // 裁剪面距离沿相机前方度量。斜射线实际走过的长度要除以夹角余弦。
        double cosine = dot(forward,primary.ray.direction);
        if (cosine<=0) return false;
        primary.tMin = c.nearDist/cosine;
        primary.tMax = c.farDist/cosine;
        return true;
    }
};

// 4.1 表面属性。sRGB 纹理先解码再插值，所有光照和日志保留线性 RGB。
double decode(double x) {
    return x<=0.04045 ? x/12.92 : std::pow((x+0.055)/1.055,2.4);
}
Vec3 textureSample(const Texture& tex, Vec2 uv) {
    // OBJ 的 V 向上，图片行号向下。重复寻址，减 0.5 对齐纹素中心。
    double u = uv.u-std::floor(uv.u), v = 1-uv.v;
    if (tex.clampV) v=1-(uv.v-std::floor(uv.v));
    else v -= std::floor(v);
    double x = u*tex.width-0.5, y = v*tex.height-0.5;
    int x0 = int(std::floor(x)), y0 = int(std::floor(y));
    double tx = x-x0, ty = y-y0;
    auto read = [&](int i,int j) {
        i = (i+tex.width)%tex.width;
        j = tex.clampV ? std::clamp(j,0,tex.height-1) : (j+tex.height)%tex.height;
        const auto* p = tex.pixels.data()+3*(size_t(j)*tex.width+i);
        Vec3 c{p[0]/255.0,p[1]/255.0,p[2]/255.0};
        return tex.sRGB ? Vec3{decode(c.x),decode(c.y),decode(c.z)} : c;
    };
    Vec3 top = read(x0,y0)*(1-tx)+read(x0+1,y0)*tx;
    Vec3 bottom = read(x0,y0+1)*(1-tx)+read(x0+1,y0+1)*tx;
    return top*(1-ty)+bottom*ty;
}

struct SurfacePoint {
    Vec3 position, normal, geometricNormal, albedo;
    Vec2 uv;
    const Material* material;
    bool entering; // 先用原始面绕序判定入射侧，再调整法线方向
    int objectID;
};

SurfacePoint surfaceAt(const FrameSnapshot& frame, const Ray& ray, const HitRecord& hit) {
    const Mesh& m = frame.scene.objects[hit.mesh];
    const Material& mat = frame.materials.at(m.materialID);
    const int* idx = m.faces.data()+3*hit.face;
    double a = 1-hit.u-hit.v, b = hit.u, c = hit.v;
    SurfacePoint p{};
    p.material = &mat;
    p.objectID = m.objectID;
    p.position = ray.origin+ray.direction*hit.t;
    Vec3 A = m.vertices[idx[0]];
    p.geometricNormal = unit(cross(m.vertices[idx[1]]-A,m.vertices[idx[2]]-A));
    // 展厅墙面按双面处理，法线朝向射线来的一侧。几何法线专用于偏移射线起点。
    p.entering = dot(p.geometricNormal,ray.direction)<0;
    if (!p.entering) p.geometricNormal = -p.geometricNormal;
    p.normal = p.geometricNormal;
    if (!m.normals.empty()) {
        Vec3 n = unit(m.normals[idx[0]]*a+m.normals[idx[1]]*b+m.normals[idx[2]]*c);
        if (dot(n,p.geometricNormal)<0) n = -n;
        if (dot(n,ray.direction)<0) p.normal = n;
    }
    p.albedo = mat.baseColor;
    if (!m.texCoords.empty()) {
        // UV 用面角编号。即使几何顶点共用，接缝两边也可以有不同 UV。
        const Vec2* t = m.texCoords.data()+3*hit.face;
        p.uv = {a*t[0].u+b*t[1].u+c*t[2].u, a*t[0].v+b*t[1].v+c*t[2].v};
        if (mat.textureEnabled && !mat.texture.pixels.empty())
            p.albedo = textureSample(mat.texture,p.uv);
    }
    return p;
}

// 5. 直接光。只在表面朝向灯光、且 P 到灯的线段没有被挡住时计算。
struct DirectLight { Vec3 diffuse, specular; bool visible = false; };

bool shadowTest(const BVH& bvh, const SurfacePoint& p, Vec3 light, double eps) {
    Vec3 origin = p.position+p.geometricNormal*eps;
    Vec3 toLight = light-origin;
    HitRecord blocker;
    return bvh.intersect({origin,unit(toLight)},eps,std::sqrt(dot(toLight,toLight)),blocker,true);
}

DirectLight computeDirect(const FrameSnapshot& frame, const BVH& bvh,
                          const SurfacePoint& p, Vec3 viewDir, bool includeSpecular) {
    const Material& m = *p.material;
    DirectLight result{};
    const Vec3 kdEff = p.albedo*m.kd;
    // 每个可见采样点累加一份 Phong 贡献，遮挡只影响当前灯。
    auto add = [&](Vec3 pos,Vec3 color,double kc,double kl,double kq,bool testShadow) {
        Vec3 d = pos-p.position;
        double r = std::sqrt(dot(d,d));
        if (r<=frame.config.epsilon) return;
        Vec3 L = d*(1/r);
        double cosine = dot(p.normal,L);
        if (cosine<=0 || dot(p.geometricNormal,L)<=0) return;
        if (testShadow && frame.shadows && shadowTest(bvh,p,pos,frame.config.epsilon)) return;
        Vec3 incident = color*(1/(kc+kl*r+kq*r*r));
        result.visible=true;
        result.diffuse = result.diffuse+kdEff*incident*cosine;
        if (includeSpecular && m.type!=MaterialType::Diffuse) {
            Vec3 R = p.normal*(2*cosine)-L;
            double rv = dot(R,viewDir);
            if (rv>0) result.specular = result.specular+m.ks*incident*std::pow(rv,m.shininess);
        }
    };
    auto point = [&](const LightState& l) {
        if (l.enabled) add(l.position,l.color*l.intensity,l.kc,l.kl,l.kq,true);
    };
    if (!frame.hasLightList()) point(frame.light);
    for (const auto& l : frame.lights) point(l);
    for (const auto& a : frame.areaLights) {
        // 与实验二一致：矩形中心测试一次遮挡，N×N 个格心均分总强度，无距离衰减。
        if (!a.enabled || (frame.shadows && shadowTest(bvh,p,a.position,frame.config.epsilon))) continue;
        int n = std::clamp(a.N,1,5);
        Vec3 color = a.color*(1.0/(n*n));
        for (int j=0;j<n;++j) for (int i=0;i<n;++i) {
            Vec3 offset{((2*i+1.0)/n-1)*a.halfX,0,((2*j+1.0)/n-1)*a.halfZ};
            add(a.position+offset,color,1,0,0,false);
        }
    }
    return result;
}

// 6. 一次漫反射回弹。固定像素和 seed 后，改墙色不会改变采样方向。
// Halton 序列给出 [0,1) 上的低差异样本。给不同像素加不同偏移以避免重复条纹。
double halton(std::uint32_t i, unsigned base) {
    double value = 0, scale = 1;
    while (i) { scale /= base; value += (i%base)*scale; i /= base; }
    return value;
}
Vec3 sampleHemisphere(Vec3 N, int sample, std::uint32_t seed) {
    double u = std::fmod(halton(sample+1,2)+halton(seed,5),1.0);
    double v = std::fmod(halton(sample+1,3)+halton(seed,7),1.0);
    double radius = std::sqrt(u), angle = 2*PI*v;
    Vec3 axis = std::abs(N.x)<0.9 ? Vec3{1,0,0} : Vec3{0,1,0};
    Vec3 T = unit(cross(axis,N)), B = cross(N,T);
    return T*(radius*std::cos(angle))+B*(radius*std::sin(angle))+N*std::sqrt(1-u);
}

struct BounceLog {
    int sample = -1, objectID = -1, face = -1;
    Vec3 direction, Q, incoming;
    double t = 0;
};
// 介质界面：I、N 均归一化，N 朝向入射介质。F 为非偏振光的能量反射率。
struct FresnelResult {
    Vec3 reflected{}, transmitted{};
    double F = 1;
    bool tir = false;
};

FresnelResult computeFresnel(Vec3 I, Vec3 N, double n1, double n2) {
    FresnelResult f;
    double ci = std::clamp(-dot(I,N),0.0,1.0);
    f.reflected = unit(I+N*(2*ci));
    if (n1==n2) { f.F=0; f.transmitted=I; return f; }
    double eta = n1/n2;
    double k = 1-eta*eta*(1-ci*ci); // Snell 定律：k = cos²θt
    if (k<=0) { f.tir=true; return f; } // 临界角及以上没有透射能流
    double ct = std::sqrt(k);
    f.transmitted = unit(I*eta+N*(eta*ci-ct));
    // 精确 Fresnel：先算两种偏振的振幅，再对平方取平均。
    double rs = (n1*ci-n2*ct)/(n1*ci+n2*ct);
    double rp = (n2*ci-n1*ct)/(n2*ci+n1*ct);
    f.F = std::clamp((rs*rs+rp*rp)*0.5,0.0,1.0);
    return f;
}

// 保留两份贡献，直接光图和 GI 图共用同一组玻璃光路。
struct Radiance { Vec3 direct{}, indirect{}; };
Radiance traceSurface(const FrameSnapshot&,const BVH&,const SurfacePoint&,Vec3,
                      std::uint32_t,int,bool,BounceLog*);

Vec3 computeIndirect(const FrameSnapshot& frame, const BVH& bvh, const SurfacePoint& p,
                     std::uint32_t pixelIndex, int depth, BounceLog* log) {
    const auto& cfg = frame.config;
    if (!cfg.enableGI || cfg.maxBounces==0 || dot(p.material->kd,p.material->kd)==0) return {};
    Vec3 sum{};
    Vec3 origin = p.position+p.geometricNormal*cfg.epsilon;
    for (int s=0; s<cfg.samples; ++s) {
        Vec3 D = sampleHemisphere(p.normal,s,cfg.seed+pixelIndex);
        if (dot(D,p.geometricNormal)<=0) continue;
        Ray bounce{origin,D};
        HitRecord hit;
        if (!bvh.intersect(bounce,cfg.epsilon,INF,hit)) continue;
        SurfacePoint q = surfaceAt(frame,bounce,hit);
        // 半球射线若遇到玻璃，继续走镜面路径。false 表示漫反射次数已经用完。
        if (q.material->recursive()) {
            sum = sum+traceSurface(frame,bvh,q,D,pixelIndex,depth,false,nullptr).direct;
            continue;
        }
        // 在普通表面 Q 处只计算灯的直接漫反射。光路为 L → Q → P → E。
        DirectLight lightQ = computeDirect(frame,bvh,q,-D,false);
        sum = sum+lightQ.diffuse;
        if (log && log->sample<0 && lightQ.visible &&
            (cfg.rightWallID<0 || q.objectID==cfg.rightWallID))
            *log = {s,q.objectID,hit.face,D,q.position,lightQ.diffuse,hit.t};
    }
    // 余弦采样 pdf=cosθ/π，抵消 Lambert 积分中的 cosθ/π。
    // 未命中或被挡住的样本也计入分母，避免暗处被错误提亮。
    return p.albedo*p.material->kd*sum*(1.0/cfg.samples);
}

// 对已经求交的表面着色。玻璃和普通模型共用 BVH，算法不需要球心、半径或焦点。
// 适用于空气中互不嵌套的封闭玻璃。点光源阴影沿直线检测，暂不求折射焦散。
Radiance traceSurface(const FrameSnapshot& frame,const BVH& bvh,const SurfacePoint& p,
                      Vec3 I,std::uint32_t pixel,int depth,bool allowDiffuse,BounceLog* log) {
    const auto& cfg = frame.config;
    if (!p.material->recursive() || !cfg.enableGI) {
        // 预览时用玻璃的基础色显示轮廓，按 F 后才进行精确折射。
        auto light = computeDirect(frame,bvh,p,-I,allowDiffuse);
        Radiance c{light.diffuse+light.specular,{}};
        if (allowDiffuse)
            c.indirect = computeIndirect(frame,bvh,p,pixel,depth,log);
        return c;
    }
    if (depth<=0) return {}; // 截断剩余的内部反射
    // 理想镜面只发一条反射射线，玻璃则根据 Ni 同时追踪反射和透射。
    // 两者共用下面的 BVH 求交、递归深度与几何法线偏移逻辑。
    const bool mirror = p.material->type==MaterialType::Mirror;
    double n1 = p.entering ? 1.0 : p.material->ior;
    double n2 = p.entering ? p.material->ior : 1.0;
    Vec3 G = p.geometricNormal;
    auto interfaceAt = [&](Vec3 normal) {
        if (!mirror) return computeFresnel(I,normal,n1,n2);
        FresnelResult reflection{};
        reflection.reflected=unit(I-normal*(2*dot(I,normal)));
        return reflection;
    };
    auto f = interfaceAt(p.normal);
    // 掠射时插值法线可能将子射线送到三角面的错误一侧，此时改用面法线。
    if (dot(f.reflected,G)<=0 || (!mirror && !f.tir && dot(f.transmitted,G)>=0))
        f = interfaceAt(G);

    Radiance total{};
    auto follow = [&](Vec3 direction,double side,Vec3 weight) {
        if (dot(weight,weight)==0) return;
        // 反射留在原介质，折射跨过界面。每次改变方向后都要重新求最近交点。
        Ray child{p.position+G*(side*cfg.epsilon),direction};
        HitRecord hit;
        Radiance c{};
        if (bvh.intersect(child,cfg.epsilon,INF,hit)) {
            auto q = surfaceAt(frame,child,hit);
            c = traceSurface(frame,bvh,q,direction,pixel,depth-1,allowDiffuse,nullptr);
        } else if (allowDiffuse) {
            c.direct = cfg.background; // 从玻璃看到展厅开口时显示背景
        }
        total.direct = total.direct+c.direct*weight;
        total.indirect = total.indirect+c.indirect*weight;
    };
    if (mirror) {
        follow(f.reflected,1,p.material->ks); // 镜面由 Ks 控制三个通道的反射强度
    } else {
        follow(f.reflected,1,{f.F,f.F,f.F});
        double t=1-f.F;
        if (!f.tir) follow(f.transmitted,-1,{t,t,t});
    }
    return total;
}

// 7、8. 图像保留线性浮点数，写入 BMP 时才截断并转为 sRGB。
struct Result {
    int width = 0, height = 0;
    std::vector<Vec3> direct, combined;
    int x = 0, y = 0, objectID = -1, face = -1;
    Vec3 P{}, normal{}, indirect{};
    BounceLog path;
};
unsigned char displayByte(double v) {
    v = std::clamp(v,0.0,1.0);
    double s = v<=0.0031308 ? 12.92*v : 1.055*std::pow(v,1.0/2.4)-0.055;
    return static_cast<unsigned char>(255*s+0.5);
}
void saveBMP(const std::string& path, int w, int h, const std::vector<Vec3>& image) {
    std::ofstream out(path,std::ios::binary);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    auto write = [&](std::uint32_t v,int bytes) {
        for (int i=0;i<bytes;++i) out.put(char((v>>(8*i))&255));
    };
    // 24 位 BMP，像素按 BGR 存储，行补齐到四字节，底行先写。
    unsigned stride = (3u*w+3u)&~3u;
    out.write("BM",2);
    write(54+stride*h,4); write(0,4); write(54,4);
    write(40,4); write(w,4); write(h,4); write(1,2); write(24,2);
    write(0,4); write(stride*h,4);
    for (int i=0;i<4;++i) write(0,4);
    for (int y=h-1;y>=0;--y) {
        for (int x=0;x<w;++x) {
            Vec3 c = image[size_t(y)*w+x];
            out.put(displayByte(c.z)); out.put(displayByte(c.y)); out.put(displayByte(c.x));
        }
        write(0,stride-3*w);
    }
    out.close();
}

std::ostream& operator<<(std::ostream& out,Vec3 v) {
    return out << '(' << v.x << ", " << v.y << ", " << v.z << ')';
}

void saveResults(const FrameSnapshot& frame,const Result& result) {
    const auto& cfg = frame.config;
    saveBMP(cfg.prefix+"_direct.bmp",result.width,result.height,result.direct);
    saveBMP(cfg.prefix+"_combined.bmp",result.width,result.height,result.combined);
    std::ofstream log(cfg.prefix+"_P.txt");
    log.exceptions(std::ios::badbit | std::ios::failbit);
    log << std::setprecision(12) << "eye=" << frame.camera.eye << " center=" << frame.camera.center
        << " seed=" << cfg.seed << " samples=" << cfg.samples
        << " GI=" << (cfg.enableGI && cfg.maxBounces==1) << '\n'
        << "pixel=(" << result.x << ", " << result.y << ") object=" << result.objectID
        << " face=" << result.face << '\n';
    if (!frame.hasLightList()) log << "light=" << frame.light.position << '\n';
    for (const auto& l : frame.lights) if (l.enabled) log << "point=" << l.position << " color=" << l.color*l.intensity << '\n';
    for (const auto& a : frame.areaLights) if (a.enabled) log << "area=" << a.position << " color=" << a.color << " N=" << a.N << '\n';
    if (result.face<0) { log << "No surface at probe pixel.\n"; return; }
    size_t i = size_t(result.y)*result.width+result.x;
    log << "P=" << result.P << " N=" << result.normal << '\n'
        << "direct_linear=" << result.direct[i] << '\n'
        << "indirect_linear=" << result.indirect << '\n'
        << "combined_linear=" << result.combined[i] << '\n';
    const auto& q = result.path;
    if (q.sample>=0)
        log << "sample=" << q.sample << " direction=" << q.direction << " t=" << q.t
            << " object=" << q.objectID << " face=" << q.face << " Q=" << q.Q
            << " incoming_linear=" << q.incoming << '\n';
    else log << "No matching lit bounce recorded.\n";
    log.close();
}

// 主入口：在同一组交点上同时生成关闭、开启回弹的图，保证机位和直接光完全一致。
Result startGI(const FrameSnapshot& frame) {
    const auto& cfg = frame.config;

    if (cfg.maxSpecularDepth<1 || cfg.maxSpecularDepth>64)
        throw std::invalid_argument("Glass depth must be in [1,64]");
    if (cfg.epsilon<=0 || cfg.maxBounces<0 || cfg.maxBounces>1 ||
        (cfg.enableGI && cfg.maxBounces && cfg.samples<=0))
        throw std::invalid_argument("Only zero or one bounce supported; check samples/epsilon");
    auto validate = [](const LightState& l) {
        if (l.enabled && (l.intensity<0 || l.kc<0 || l.kl<0 || l.kq<0 || l.kc+l.kl+l.kq<=0))
            throw std::invalid_argument("Invalid light attenuation");
    };
    if (!frame.hasLightList()) validate(frame.light);
    for (const auto& l : frame.lights) validate(l);
    for (const Mesh& m : frame.scene.objects) {
        const auto& mat = frame.materials.at(m.materialID);
        if (mat.type==MaterialType::Dielectric && (!std::isfinite(mat.ior) || mat.ior<=0))
            throw std::invalid_argument("Invalid glass IOR");
        const auto& t = mat.texture;
        if (mat.textureEnabled && !t.pixels.empty() &&
            (t.width<=0 || t.height<=0 || t.pixels.size()!=size_t(t.width)*t.height*3))
            throw std::invalid_argument("Expected RGB8 texture");
    }

    // 1. 只在开始时构建一次 BVH，之后所有射线共享它。
    BVH bvh(frame.scene);
    Camera camera(frame.camera,cfg.width);
    Result result;
    result.width = camera.width; result.height = camera.height;
    result.x = cfg.probeX<0 ? camera.width/2 : cfg.probeX;
    result.y = cfg.probeY<0 ? camera.height/2 : cfg.probeY;
    if (result.x>=camera.width || result.y>=camera.height)
        throw std::invalid_argument("Probe pixel outside image");
    result.direct.assign(size_t(camera.width)*camera.height,cfg.background);
    result.combined = result.direct;

    // 2. 遍历屏幕像素。图像的第一行是最上面一行。
    auto renderRow = [&](int y) {
        for (int x=0;x<camera.width;++x) {
            size_t i = size_t(y)*camera.width+x;
            bool probe = x==result.x && y==result.y;

            // 3. 经过像素中心生成相机主射线。
            PrimaryRay primary;
            if (!camera.generatePrimaryRay(x,y,primary)) continue;

            // 4. 在近远裁剪面内寻找最近三角形，恢复 P、N、UV 和材质。
            HitRecord hit;
            if (!bvh.intersect(primary.ray,primary.tMin,primary.tMax,hit)) continue;
            SurfacePoint p = surfaceAt(frame,primary.ray,hit);

            // 5～7. 普通表面执行直接光和一次回弹，玻璃递归追踪反射、折射两条路径。
            auto color = traceSurface(frame,bvh,p,primary.ray.direction,std::uint32_t(i),
                                      cfg.maxSpecularDepth,true,probe ? &result.path : nullptr);
            result.direct[i] = color.direct;
            result.combined[i] = color.direct+color.indirect;
            if (probe) {
                result.P = p.position; result.normal = p.normal;
                result.objectID = p.objectID; result.face = hit.face;
                result.indirect = color.indirect;
            }
        }
    };
    // 每个线程独占一行输出，几何和材质只读，采样序列由像素编号决定。
    int count = std::clamp(cfg.workers,1,std::min(camera.height,32));
    std::atomic<int> nextRow{0};
    auto renderRows = [&]() {
        for (;;) {
            int y = nextRow.fetch_add(1);
            if (y>=camera.height) break;
            renderRow(y);
        }
    };
    std::vector<std::future<void>> jobs;
    for (int i=1;i<count;++i) jobs.push_back(std::async(std::launch::async,renderRows));
    renderRows();
    for (auto& job : jobs) job.get();
    // 8. 传空前缀只返回缓冲区，便于在小组窗口中显示。
    if (!cfg.prefix.empty()) saveResults(frame,result);
    return result;
}

// 组员接口适配层。让 Source 提供下列四个方法，在同一帧内采集，渲染期间不再读全局变量。
// 示例：在 GLUT keyboard 的 switch 内写 case 'f': gi::onGIKeyPressed(source); break;
// 大网格可先在主线程 captureFrame，然后把快照移动给工作线程调用 startGI。
template<class Source>
FrameSnapshot captureFrame(Source& source, RayTraceConfig config = {}) {
    FrameSnapshot frame;
    frame.camera = source.getCameraState();
    frame.scene = source.getSceneSnapshot();
    frame.light = source.getLightState();
    for (const Mesh& m : frame.scene.objects) {
        if (!frame.materials.count(m.materialID))
            frame.materials.emplace(m.materialID,source.getMaterial(m.materialID));
    }
    frame.config = config;
    return frame;
}

template<class Source>
Result onGIKeyPressed(Source& source, RayTraceConfig config = {}) {
    return startGI(captureFrame(source,config));
}

} // namespace gi

#ifdef GI_DEMO
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#pragma comment(lib,"opengl32.lib")
#pragma comment(lib,"user32.lib")
#pragma comment(lib,"gdi32.lib")
#endif
// 独立联调样例：四面房间、斜放的白色展板和挡板。编号故意不连续。
// 仅在 /DGI_DEMO 下编译，正式接入小组项目时无需这些模拟数据。
namespace {
using namespace gi;
struct DemoSource {
    Scene scene;
    std::map<int,Material> materials;
    CameraState getCameraState() const {
        CameraState c;
        c.eye = {0,0,8}; c.winX = 1.08; c.winY = 0.81;
        return c;
    }
    Scene getSceneSnapshot() const { return scene; }
    LightState getLightState() const {
        LightState l;
        l.position = {0,2.7,1.5};
        return l;
    }
    Material getMaterial(int id) const { return materials.at(id); }
    void quad(int id, Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 color) {
        Mesh mesh;
        mesh.objectID = id; mesh.materialID = id+100;
        mesh.vertices = {a,b,c,d};
        mesh.faces = {0,1,2,0,2,3};
        mesh.texCoords = {{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
        materials[mesh.materialID].baseColor = color;
        scene.objects.push_back(mesh);
    }
    // 纬度从北极到南极，经度绕 Y 轴一周。两极各用一个顶点，经度接缝共享顶点。
    // 三角形按外侧逆时针排列，进入/离开玻璃由绕序决定，顶点法线用于平滑折射。
    void addGlassSphere(Vec3 center,double radius,int lat,int lon) {
        Mesh m;
        m.objectID=70; m.materialID=170;
        auto vertex = [&](Vec3 n) {
            m.vertices.push_back(center+n*radius);
            m.normals.push_back(n);
        };
        vertex({0,1,0});
        for (int i=1;i<lat;++i) {
            double theta = PI*i/lat;
            for (int j=0;j<lon;++j) {
                double phi = 2*PI*j/lon;
                vertex({std::sin(theta)*std::cos(phi),std::cos(theta),
                        std::sin(theta)*std::sin(phi)});
            }
        }
        int south = int(m.vertices.size());
        vertex({0,-1,0});
        for (int j=0;j<lon;++j) {
            int a=1+j, b=1+(j+1)%lon;
            m.faces.insert(m.faces.end(),{0,b,a});
            for (int i=1;i<lat-1;++i) {
                m.faces.insert(m.faces.end(),{a,b,a+lon,b,b+lon,a+lon});
                a+=lon; b+=lon;
            }
            m.faces.insert(m.faces.end(),{a,b,south});
        }
        Material& glass = materials[m.materialID];
        glass.type=MaterialType::Dielectric; glass.ior=1.5;
        glass.baseColor={0.38,0.66,0.85}; // 仅用于未按 F 时的预览
        scene.objects.push_back(std::move(m));
    }

    DemoSource() {
        quad(10,{-4,-2,3},{4,-2,3},{4,-2,-4},{-4,-2,-4},{0.8,0.8,0.8});
        quad(20,{-4,-2,-4},{4,-2,-4},{4,3,-4},{-4,3,-4},{0.85,0.85,0.85});
        quad(30,{-4,-2,3},{-4,-2,-4},{-4,3,-4},{-4,3,3},{0.85,0.1,0.1});
        quad(40,{4,-2,-4},{4,-2,3},{4,3,3},{4,3,-4},{0.1,0.85,0.1});
        quad(50,{-1,-2,1},{1,-2,-1},{1,1.3,-1},{-1,1.3,1},{0.95,0.95,0.95});
        quad(60,{-2.7,-2,-1},{-1.7,-2,-1},{-1.7,0.5,-1},{-2.7,0.5,-1},{0.5,0.55,0.6});
        // 棋盘格提供直线参照，便于观察透过球体产生的倒像与弯曲。
        auto& floor = materials[110];
        floor.textureEnabled=true;
        auto& tex = floor.texture;
        tex.width=512; tex.height=448;
        for (int y=0;y<tex.height;++y)
            for (int x=0;x<tex.width;++x) {
                unsigned char c = ((x/32+y/32)%2) ? 225 : 112;
                tex.pixels.insert(tex.pixels.end(),{c,c,c});
            }
        addGlassSphere({-1.15,-0.98,2.32},1.02,48,96);
    }
};
#ifdef _WIN32

// 窗口只负责显示。把 CPU 算好的线性 RGB 转成连续的 RGB8，重绘时无需重新光追。
struct Preview {
    int width, height;
    std::vector<unsigned char> rgb;

    explicit Preview(const Result& r,bool pair=true)
        : width(pair ? 2*r.width+4 : r.width), height(r.height) {
        rgb.reserve(size_t(width)*height*3);
        auto append = [this](Vec3 c) {
            rgb.push_back(displayByte(c.x));
            rgb.push_back(displayByte(c.y));
            rgb.push_back(displayByte(c.z));
        };
        // 每行依次放直接光、4 像素分隔线、直接光 + 一次回弹。
        for (int y=0; y<height; ++y) {
            size_t row = size_t(y)*r.width;
            for (int x=0; x<r.width; ++x) append(r.direct[row+x]);
            if (!pair) continue;
            for (int x=0; x<4; ++x) append({});
            for (int x=0; x<r.width; ++x) append(r.combined[row+x]);
        }
    }

    void draw(HWND window, HDC dc) const {
        RECT rect{};
        GetClientRect(window,&rect);
        int w = rect.right, h = rect.bottom;
        if (w<=0 || h<=0) return;
        float scale = std::min(float(w)/width,float(h)/height);
        int vw = std::max(1,int(width*scale)), vh = std::max(1,int(height*scale));
        glClearColor(0.06f,0.07f,0.09f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        glViewport((w-vw)/2,(h-vh)/2,vw,vh);
        glPixelStorei(GL_UNPACK_ALIGNMENT,1); // RGB8 行尾没有额外填充
        glRasterPos2f(-1.0f,1.0f);           // 默认单位矩阵下的视口左上角
        glPixelZoom(scale,-scale);           // CPU 第 0 行在最上面，向下画
        glDrawPixels(width,height,GL_RGB,GL_UNSIGNED_BYTE,rgb.data());
        SwapBuffers(dc);
    }
};

// 打开窗口时只算快速预览。G 捕获当前墙色的快照，工作线程不访问窗口或实时场景。
struct Viewer {
    DemoSource& source;
    RayTraceConfig cfg;
    HDC dc = nullptr;
    bool useGray = false, showGI = false;
    std::unique_ptr<Preview> quick[2], offline[2];
    std::future<Result> task;
    int pending = -1;

    Viewer(DemoSource& s,RayTraceConfig c) : source(s),cfg(c) {
        for (int i=0;i<2;++i) {
            auto frame = snapshot(i);
            frame.config.enableGI=false;
            frame.config.prefix.clear();
            quick[i]=std::make_unique<Preview>(startGI(frame),false);
        }
    }
    FrameSnapshot snapshot(int gray) {
        auto frame = captureFrame(source,cfg);
        if (gray) frame.materials.at(140).baseColor={0.5,0.5,0.5};
        frame.config.prefix = gray ? "gray" : "green";
        return frame;
    }
    void refresh(HWND window) {
        std::wstring title = useGray ? L"灰墙" : L"绿墙";
        if (pending>=0) title += L"  |  正在离线计算 GI 和精确菲涅耳…";
        else if (showGI) title += L"  |  左：玻璃直接光    右：玻璃 + 一次回弹    F 返回预览";
        else title += L"  |  预览（蓝色为玻璃网格）    F 开启 GI 和精确菲涅耳";
        title += L"    空格切换墙色    Esc 退出";
        SetWindowTextW(window,title.c_str());
        InvalidateRect(window,nullptr,FALSE);
    }
    void request(HWND window) {
        if (!showGI || offline[useGray]) { refresh(window); return; }
        auto frame = snapshot(useGray);
        if (!SetTimer(window,1,100,nullptr)) throw std::runtime_error("Cannot start GI timer");
        task = std::async(std::launch::async,[f=std::move(frame)] { return startGI(f); });
        pending = int(useGray);
        refresh(window);
    }
    void poll(HWND window) {
        if (pending<0 || task.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        KillTimer(window,1);
        offline[pending] = std::make_unique<Preview>(task.get());
        pending=-1;
        refresh(window);
    }
};

LRESULT CALLBACK previewProc(HWND window, UINT msg, WPARAM key, LPARAM data) {
    auto* view = reinterpret_cast<Viewer*>(GetWindowLongPtrW(window,GWLP_USERDATA));
    if (view && msg==WM_PAINT) {
        PAINTSTRUCT ps{};
        BeginPaint(window,&ps);
        auto& image = view->showGI && view->pending<0 ?
                      view->offline[view->useGray] : view->quick[view->useGray];
        image->draw(window,view->dc);
        EndPaint(window,&ps);
        return 0;
    }
    if (view && (msg==WM_TIMER || (msg==WM_KEYDOWN && (key=='F' || key==VK_SPACE)))) {
        try {
            if (msg==WM_TIMER) view->poll(window);
            else if (view->pending<0 && !(data & (1L<<30))) {
                if (key=='F') view->showGI = !view->showGI;
                else view->useGray = !view->useGray;
                view->request(window);
            }
        } catch (const std::exception& e) {
            KillTimer(window,1);
            view->pending=-1;
            view->showGI=false;
            view->refresh(window);
            MessageBoxA(window,e.what(),"GI error",MB_ICONERROR);
        }
        return 0;
    }
    if (msg==WM_CLOSE || (msg==WM_KEYDOWN && key==VK_ESCAPE)) {
        PostQuitMessage(0); // 退出消息循环后先释放 GL 上下文，再销毁窗口
        return 0;
    }
    return DefWindowProcW(window,msg,key,data);
}

int showPreview(DemoSource& source, RayTraceConfig cfg) {
    Viewer view(source,cfg);
    WNDCLASSW wc{};
    wc.style = CS_OWNDC | CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = previewProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursorW(nullptr,MAKEINTRESOURCEW(32512));
    wc.lpszClassName = L"GIComparison";
    if (!RegisterClassW(&wc)) throw std::runtime_error("Cannot register preview window");
    HWND window = CreateWindowW(wc.lpszClassName,L"GI",WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,CW_USEDEFAULT,1100,460,nullptr,nullptr,wc.hInstance,nullptr);
    if (!window) throw std::runtime_error("Cannot create preview window");

    // WGL 将 Windows 窗口的设备上下文与 OpenGL 关联，不需要额外安装 GLUT。
    view.dc = GetDC(window);
    PIXELFORMATDESCRIPTOR fmt{};
    fmt.nSize = sizeof(fmt);
    fmt.nVersion = 1;
    fmt.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    fmt.iPixelType = PFD_TYPE_RGBA;
    fmt.cColorBits = 24;
    int format = ChoosePixelFormat(view.dc,&fmt);
    HGLRC gl = format && SetPixelFormat(view.dc,format,&fmt)
        ? wglCreateContext(view.dc) : nullptr;
    bool ready = gl && wglMakeCurrent(view.dc,gl);
    MSG msg{};
    int status = 0;
    if (ready) {
        SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(&view));
        view.refresh(window);
        ShowWindow(window,SW_SHOW);
        while ((status=GetMessageW(&msg,nullptr,0,0))>0) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        wglMakeCurrent(nullptr,nullptr);
    }
    if (gl) wglDeleteContext(gl);
    ReleaseDC(window,view.dc);
    DestroyWindow(window);
    if (!ready) throw std::runtime_error("Cannot initialize OpenGL");
    return status<0 ? 1 : 0;
}
#endif
}

int main(int argc, char** argv) {
    try {
        DemoSource source;
        gi::RayTraceConfig cfg;
        cfg.workers = std::clamp(int(std::thread::hardware_concurrency()),1,12);
        cfg.rightWallID = 40;
#ifdef _WIN32
        if (argc<2 || std::string(argv[1])!="--no-window")
            return showPreview(source,cfg);
#endif
        // 无窗口自测：垂直入射反射率为 4%，从玻璃向空气以 60 度入射产生全反射。
        auto normal = gi::computeFresnel({0,0,-1},{0,0,1},1,1.5);
        auto oblique = gi::computeFresnel({std::sqrt(0.75),0,-0.5},{0,0,1},1,1.5);
        auto internal = gi::computeFresnel({std::sqrt(0.75),0,-0.5},{0,0,1},1.5,1);
        if (std::abs(normal.F-0.04)>1e-10 || std::abs(oblique.F-0.08918671)>1e-7 ||
            !internal.tir || internal.F!=1 || std::abs(oblique.transmitted.x-std::sqrt(0.75)/1.5)>1e-10)
            throw std::runtime_error("Fresnel test failed");
        // 穿过球心的测试射线应依次命中同一个网格的正面和背面。
        auto frame = gi::captureFrame(source,cfg);
        gi::BVH bvh(frame.scene);
        auto& ball = frame.scene.objects.back();
        gi::Vec3 center = (ball.vertices.front()+ball.vertices.back())*0.5;
        gi::Ray ray{frame.camera.eye,gi::unit(center-frame.camera.eye)};
        for (bool entering : {true,false}) {
            gi::HitRecord hit;
            if (!bvh.intersect(ray,cfg.epsilon,gi::INF,hit))
                throw std::runtime_error("Glass intersection missing");
            auto p = gi::surfaceAt(frame,ray,hit);
            if (p.material->type!=MaterialType::Dielectric || p.entering!=entering || gi::dot(ray.direction,p.normal)>-0.999)
                throw std::runtime_error("Glass winding or normal failed");
            ray.origin = p.position+ray.direction*cfg.epsilon;
        }
        std::cout << "PASS: closed glass path, Fresnel angles and total internal reflection.\n";
        cfg.prefix = "green";
        auto green = gi::onGIKeyPressed(source,cfg);
        source.materials.at(140).baseColor = {0.5,0.5,0.5};
        cfg.prefix = "gray";
        auto gray = gi::onGIKeyPressed(source,cfg);
        size_t i = size_t(green.y)*green.width+green.x;
        gi::Vec3 diff = green.direct[i]-gray.direct[i];
        std::cout << "P=" << green.P << " direct=" << green.direct[i]
                  << "\nIndirect green=" << green.indirect << " gray=" << gray.indirect << '\n';
        if (green.objectID!=50 || green.path.objectID!=40 || gi::dot(diff,diff)>1e-18 ||
            green.indirect.y<=gray.indirect.y || green.indirect.x>=gray.indirect.x)
            throw std::runtime_error("Wall comparison failed");
        std::cout << "PASS: same camera, same direct light, changed indirect light.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
#endif

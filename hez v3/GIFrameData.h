// GIFrameData.h —— 接入层与展厅之间的“纯数据”边界。
//
// 这里只出现普通结构体，没有任何 gi:: 类型，所以：
//   1) 主程序和组员模块不需要 #include GI.cpp，也不会和“GI.cpp 从生成中排除”冲突；
//   2) 四个模块的数据在按键那一瞬间被读成一份快照，光追期间不再碰全局状态。
//
// 本层要求：支持**任意盏点光源**和**任意块矩形面光源**。
// 面光源不改光追模块，而是在接入层展开成若干点光源样本（见 接入说明.md 2.1）。
//
// 只需要实现 GIFrameData.cpp 里的 captureExhibitFrame()，其余文件不用改。
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

struct ExhibitVec3 {
    double x = 0, y = 0, z = 0;
};

// 陈凯宁：相机。
struct ExhibitCamera {
    enum class Projection { Perspective, Orthographic };

    Projection projection = Projection::Perspective;
    ExhibitVec3 eye{ 0, 0, 8 };       // 相机位置
    ExhibitVec3 center{ 0, 0, 0 };    // 观察目标点（有朝向向量时填 eye + forward）
    ExhibitVec3 up{ 0, 1, 0 };        // 上方向，不能与 eye→center 平行

    double fovYDeg = 45.0;            // 透视：gluPerspective 的第一个参数
    double aspect = 0.0;              // 透视：0 表示用 canvasWidth / canvasHeight
    double nearDist = 2.0, farDist = 1000.0;   // 裁剪面距离，沿相机前方度量

    double orthoHalfW = 2.0, orthoHalfH = 1.5; // 正交：glOrtho 的半宽、半高

    int canvasWidth = 800, canvasHeight = 600;  // 当前 3D 画布的像素宽高（不是窗口宽高）

    // glViewport 的四个数，原点在左下角。宽高都填 0 表示铺满整块画布，
    // 与 GL 把画面拉伸到整个视口的行为一致。
    int viewportX = 0, viewportY = 0, viewportW = 0, viewportH = 0;
};

// 蒋征昂：场景中的一个网格，一个网格对应一种材质。
struct ExhibitMesh {
    int objectID = -1, materialID = -1;
    std::vector<ExhibitVec3> vertices;            // 已做完模型变换的世界坐标
    std::vector<int> faces;                       // 每 3 个下标一个三角形
    std::vector<ExhibitVec3> normals;             // 每顶点一个世界空间单位法线，可空
    std::vector<std::array<double, 2>> texCoords; // 每面角一份 UV，与 faces 等长，可空
};

// 唐政宇：贴图。pixels 是已解码的 RGB8，从上到下逐行排列。
struct ExhibitTexture {
    int width = 0, height = 0;
    std::vector<unsigned char> pixels;
    bool sRGB = true;
};

// 唐政宇：材质。baseColor 为线性 RGB。
struct ExhibitMaterial {
    ExhibitVec3 baseColor{ 1, 1, 1 };
    double ka = 0, kd = 0.7, ks = 0.1, shininess = 32;
    bool textureEnabled = false;
    ExhibitTexture texture;
    bool glass = false;
    double ior = 1.5;
};

// 唐政宇：一盏点光源。距离衰减分母为 kc + kl*r + kq*r*r，无衰减填 1, 0, 0。
struct ExhibitLight {
    ExhibitVec3 position{ 3, 3, 4 };
    ExhibitVec3 color{ 1, 1, 1 };
    double intensity = 1;
    double kc = 1, kl = 0, kq = 0;
};

// 唐政宇：一块矩形面光源（灯箱、发光天花板、面光板都用这个）。
// 位置写成中心 + 两条半边向量，可任意朝向、任意拉伸：
//   四个角 = center ± halfU ± halfV，面积 = 4·|halfU × halfV|。
// radiance 是线性 RGB 乘子，总强度 = radiance × 面积，
// 接入层会把它平均摊到 samples 个点光源样本上（样本越多阴影越软，耗时线性增加）。
struct ExhibitAreaLight {
    ExhibitVec3 center{ 0, 2.9, 0.5 };
    ExhibitVec3 halfU{ 1.2, 0, 0 };     // 一条半边，不能为 0
    ExhibitVec3 halfV{ 0, 0, 0.5 };     // 另一条半边，不能与 halfU 平行
    ExhibitVec3 color{ 1, 1, 1 };
    double radiance = 3.0;
    int samples = 9;                    // 每边约 √samples 个样本，最终取 m×m 个
    double kc = 1, kl = 0, kq = 0;      // 与点光源相同的衰减，通常保持 1,0,0
};

// 一次按键对应的完整快照。
struct ExhibitFrameData {
    ExhibitCamera camera;
    std::vector<ExhibitMesh> objects;
    std::vector<ExhibitLight> lights;           // 点光源，可以为空
    std::vector<ExhibitAreaLight> areaLights;   // 面光源，可以为空
    std::map<int, ExhibitMaterial> materials;   // 按材质编号索引，编号可以不连续
    bool valid = false;                         // 采集失败时置 false，接入层会给出可读提示
    std::string source;                         // 只用于状态栏和日志
};

// 接入者实现（GIFrameData.cpp）：在按键这一瞬间把四个模块的当前数据读成一份快照。
ExhibitFrameData captureExhibitFrame();
//（注：内容由AI生成）

// GIFrameData.cpp —— 【只需要改这个文件】
//
// 四个 read* 函数就是接入点：按键那一瞬间，把陈凯宁的相机、蒋征昂的场景、
// 唐政宇的灯光和材质读成一份纯数据快照。下面先放了一套可以立刻跑通的占位
// 展厅，接完真实模块后把占位部分删掉即可（保留函数外壳和 TODO 的位置）。
//
// 约定：
//   · 所有坐标、方向都在同一个世界坐标系里，单位与项目一致；
//   · 顶点必须是已经做完模型变换的世界坐标，别把模型矩阵留给光追；
//   · 每个 mesh 只对应一种材质；一个模型多种材质就拆成多个 mesh；
//   · 贴图 UV 按“面角”存：faces 有多少个下标，texCoords 就有多少份；
//   · 视野外、被遮挡的几何也要给，它们同样会投影和出现在反射里。

#include "GIFrameData.h"

namespace {

// ===========================================================================
// 陈凯宁 · 相机
// ===========================================================================
ExhibitCamera readCamera() {
    ExhibitCamera c;

    // ---- 真实接入（示例）--------------------------------------------------
    // c.eye    = { cam.position.x, cam.position.y, cam.position.z };
    // c.center = { cam.target.x,   cam.target.y,   cam.target.z   };
    //   · 只有朝向向量时写 c.center = { eye.x + f.x, eye.y + f.y, eye.z + f.z };
    // c.up     = { cam.up.x, cam.up.y, cam.up.z };
    //
    //   · 透视投影：c.projection = ExhibitCamera::Projection::Perspective;
    //     c.fovYDeg = cam.fovy;            // gluPerspective 的第一个参数
    //     c.aspect  = cam.aspect;          // 不想单独存就填 0，自动用画布宽高比
    //   · 正交投影：c.projection = ExhibitCamera::Projection::Orthographic;
    //     c.orthoHalfW = (right - left) / 2; c.orthoHalfH = (top - bottom) / 2;
    //
    // c.nearDist = cam.znear;  c.farDist = cam.zfar;
    //
    //   · 画布尺寸：只算 3D 视图那块，不要把侧边栏、按钮算进去。
    // c.canvasWidth = canvasW; c.canvasHeight = canvasH;
    //
    //   · 如果 3D 视图不是铺满整个 GL 窗口，把当前 glViewport 的四个数抄进来，
    //     原点在左下角；铺满就留 0 宽高（接入层会铺满并做 Y 翻转）。
    // c.viewportX = vpX; c.viewportY = vpY; c.viewportW = vpW; c.viewportH = vpH;
    // ---------------------------------------------------------------------

    // 占位：800×600 画布，fov 45°，站在 (0,0,8) 看原点。
    c.eye = { 0, 0, 8 };
    c.center = { 0, 0, 0 };
    c.up = { 0, 1, 0 };
    c.fovYDeg = 45;
    c.nearDist = 2;
    c.farDist = 1000;
    c.canvasWidth = 800;
    c.canvasHeight = 600;
    return c;
}

// ===========================================================================
// 占位展厅（联调用，接线后整段删除）
// ===========================================================================
struct PlaceholderExhibit {
    std::vector<ExhibitMesh> objects;
    std::map<int, ExhibitMaterial> materials;
};

PlaceholderExhibit buildPlaceholder() {
    PlaceholderExhibit p;

    auto quad = [&p](int objectID, ExhibitVec3 a, ExhibitVec3 b, ExhibitVec3 c, ExhibitVec3 d,
                     ExhibitVec3 color) {
        ExhibitMesh mesh;
        mesh.objectID = objectID;
        mesh.materialID = objectID + 100;
        mesh.vertices = { a, b, c, d };
        mesh.faces = { 0, 1, 2, 0, 2, 3 };
        mesh.texCoords = { { 0,0 },{ 1,0 },{ 1,1 },{ 0,0 },{ 1,1 },{ 0,1 } };
        ExhibitMaterial material;
        material.baseColor = color;
        p.materials[mesh.materialID] = material;
        p.objects.push_back(std::move(mesh));
    };

    quad(10, { -4,-2,3 }, { 4,-2,3 }, { 4,-2,-4 }, { -4,-2,-4 }, { 0.80, 0.80, 0.80 });  // 地面
    quad(20, { -4,-2,-4 }, { 4,-2,-4 }, { 4,3,-4 }, { -4,3,-4 }, { 0.85, 0.85, 0.85 });  // 后墙
    quad(30, { -4,-2,3 }, { -4,-2,-4 }, { -4,3,-4 }, { -4,3,3 }, { 0.85, 0.10, 0.10 });  // 左墙
    quad(40, { 4,-2,-4 }, { 4,-2,3 }, { 4,3,3 }, { 4,3,-4 }, { 0.10, 0.85, 0.10 });     // 绿墙
    quad(50, { -1,-2,1 }, { 1,-2,-1 }, { 1,1.3,-1 }, { -1,1.3,1 }, { 0.95, 0.95, 0.95 }); // 倾斜展板
    quad(60, { -2.7,-2,-1 }, { -1.7,-2,-1 }, { -1.7,0.5,-1 }, { -2.7,0.5,-1 }, { 0.50, 0.55, 0.60 }); // 挡板
    return p;
}

const PlaceholderExhibit& placeholder() {
    static const PlaceholderExhibit data = buildPlaceholder();
    return data;
}

// ===========================================================================
// 蒋征昂 · 场景
// ===========================================================================
std::vector<ExhibitMesh> readScene() {
    // ---- 真实接入（示例）--------------------------------------------------
    // std::vector<ExhibitMesh> objects;
    // for (const auto& src : scene.getAllMeshes()) {   // 组员的场景遍历函数
    //     ExhibitMesh mesh;
    //     mesh.objectID = src.objectID;                 // 稳定编号
    //     mesh.materialID = src.materialID;
    //     for (const auto& v : src.worldVertex) mesh.vertices.push_back({ v.x, v.y, v.z });
    //     mesh.faces = src.triangles;                    // 每 3 个下标一个三角形
    //     for (const auto& n : src.worldNormal) mesh.normals.push_back({ n.x, n.y, n.z });
    //     for (const auto& t : src.faceUV) mesh.texCoords.push_back({ t.u, t.v });
    //     objects.push_back(std::move(mesh));
    // }
    // return objects;
    // ---------------------------------------------------------------------
    return placeholder().objects;
}

// ===========================================================================
// 唐政宇 · 灯光（多盏点光源）
// ===========================================================================
std::vector<ExhibitLight> readLights() {
    // ---- 真实接入（示例）--------------------------------------------------
    // std::vector<ExhibitLight> lights;
    // for (const auto& src : lightRig.all()) {           // 组员的灯光遍历函数
    //     ExhibitLight l;
    //     l.position  = { src.pos.x, src.pos.y, src.pos.z };
    //     l.color     = { src.r, src.g, src.b };          // 线性 RGB，0..1
    //     l.intensity = src.intensity;
    //     l.kc = src.kc; l.kl = src.kl; l.kq = src.kq;    // 无衰减填 1, 0, 0
    //     lights.push_back(l);
    // }
    // return lights;                                     // 至少一盏，顺序不影响结果
    // ---------------------------------------------------------------------
    // 占位：一盏白色主光 + 一盏偏蓝的补光，地板上能看到两条不同方向的影子。
    std::vector<ExhibitLight> lights;
    ExhibitLight key;
    key.position = { 0, 2.7, 1.5 };
    lights.push_back(key);

    ExhibitLight fill;
    fill.position = { 2.9, 1.6, 2.6 };
    fill.color = { 0.55, 0.70, 1.00 };
    fill.intensity = 0.55;
    lights.push_back(fill);
    return lights;
}

// ===========================================================================
// 唐政宇 · 材质
// ===========================================================================
std::map<int, ExhibitMaterial> readMaterials() {
    // ---- 真实接入（示例）--------------------------------------------------
    // std::map<int, ExhibitMaterial> materials;
    // for (const auto& src : materialLib.all()) {
    //     ExhibitMaterial m;
    //     m.baseColor = { src.r, src.g, src.b };        // 纯色用线性 RGB
    //     m.kd = src.kd; m.ks = src.ks; m.shininess = src.shininess;
    //     m.glass = src.isGlass; m.ior = src.ior;       // 玻璃网格需封闭、法线朝外
    //     if (src.hasTexture) {
    //         m.textureEnabled = true;
    //         m.texture.width = src.texW; m.texture.height = src.texH;
    //         m.texture.pixels = src.rgb8;              // 已解码，从上到下，宽×高×3
    //         m.texture.sRGB = true;                    // 普通图片为 true
    //     }
    //     materials[src.id] = std::move(m);
    // }
    // return materials;
    // ---------------------------------------------------------------------
    return placeholder().materials;
}

} // namespace

ExhibitFrameData captureExhibitFrame() {
    ExhibitFrameData frame;
    frame.camera = readCamera();
    frame.objects = readScene();
    frame.lights = readLights();
    frame.materials = readMaterials();
    frame.valid = !frame.objects.empty() && !frame.lights.empty();
    frame.source = frame.valid ? "placeholder exhibit" : "empty";
    return frame;
}
//（注：内容由AI生成）

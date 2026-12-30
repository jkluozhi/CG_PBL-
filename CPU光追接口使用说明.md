# CPU 光追接口使用说明

漫游到任意机位，按一次 F，光追模块就用当时屏幕上那一帧生成两张图。相机、挡板、灯光和材质都要取自同一帧。无需切换到预设机位。

## 唐政宇场景联调

打开 [GI_Tang.sln](GI_Tang.sln)，选择 Release x86，按 F5。按 F 计算当前场景，完成后空格切换直接光与 GI，再按 F 返回。G 仍切换光栅着色，9 开关第二点光源，分号开关面光源，/ 移动挡板。图片和日志在 GI_build/Tang/Release。运行 GI_Tang.exe --test 可验证转换和渲染。

[GI_Tang.cpp](GI_Tang.cpp) 独立读取唐政宇的文件内变量，仅编译这一份入口。请勿同时编译 tang/PBL_Lighting.cpp、GI.cpp 或 hez/GIIntegration.cpp。hez 原入口仍监听 G，并沿用单灯接口。

多灯调用直接将快照交给 gi::startGI。填 frame.lights 和 frame.areaLights，任一非空就替代旧的 frame.light。若需要用空数组表示全部关灯，设置 frame.useLightList=true。矩形面光源沿 XZ 平面，halfX、halfZ 为半宽和半深，N 为每轴采样数（1～5），用中心点检测遮挡。点光源颜色已含强度时 intensity 填 1。kd 和 ks 可分别赋 gi::Vec3，旧标量自动复制到三个通道。贴图与 kd 逐通道相乘，uvScale 在复制面角时应用一次。

CPU 端固定逐交点 Phong，使用 BVH 阴影射线，不叠加光栅版的常量环境光，因此阴影边界和亮度可能不同。

## 1. 贺恩泽 · 接入按键

项目使用 C++17 和 UTF-8。当前 [GI.cpp](GI.cpp) 是单文件实现，只在一个接入用的 .cpp 里包含它，并在 VS 中将 GI.cpp 本身设为“从生成中排除”，避免重复定义。接入主程序时不要定义 `GI_DEMO`。如果项目引入 Windows.h，请在包含它之前定义 `NOMINMAX`。

把各模块的数据读取函数集中到一个 `ExhibitSource` 对象里。下面四个方法由接入层转调用各组员的现有函数，方法名和返回类型按下方约定。无需继承任何类。

```cpp
#include "GI.cpp"

struct ExhibitSource {
    gi::CameraState getCameraState();       // 陈凯宁
    gi::Scene       getSceneSnapshot();     // 蒋征昂
    gi::LightState  getLightState();        // 唐政宇
    gi::Material    getMaterial(int id);    // 唐政宇，id 是材质编号
};

gi::Result renderCurrentFrame(ExhibitSource& source) {
    gi::RayTraceConfig cfg;
    cfg.width = 320;        // 高度按原画布比例推算
    cfg.samples = 32;       // 每个有效表面点的半球采样数
    cfg.prefix = "GI";      // 输出到进程工作目录
    return gi::onGIKeyPressed(source, cfg);
}
```

以上四个方法需要补上函数体。可参考 [DemoSource 的完整实现](GI.cpp#L744)。在键盘回调中用已连接当前展厅的 `source` 调用，将结果保存在回调结束后仍可访问的 `gi::Result lastGI` 中。

```cpp
case 'f':
case 'F':
    try {
        lastGI = renderCurrentFrame(source);
    } catch (const std::exception& e) {
        std::cerr << "GI failed: " << e.what() << '\n';
    }
    break;
```

只在按下时触发一次，过滤长按重复事件。当前调用是同步的，计算期间会占用调用线程。如果要继续漫游，在主线程按键时执行 `auto frame = gi::captureFrame(source, cfg);`，把快照按值移动到工作线程执行 `gi::startGI(frame)`，完成后将结果交回主线程显示。这两步等价于一次 `onGIKeyPressed`，二选一即可。

## 2. 各模块需要返回的数据

数据类型见 [GI.cpp 第 54～130 行](GI.cpp#L54)。所有位置和方向使用同一个世界坐标系。按键时保存数据副本，避免计算中途读取下一帧的状态。

### 陈凯宁 · getCameraState()

返回 `gi::CameraState`。

| 字段 | 填写方式 |
|---|---|
| `eye / center / up` | 相机位置、观察目标点、上方向。如果已有朝向向量，填 `center = eye + forward`。 |
| `perspective / d` | 透视填 true，正交填 false。相机局部朝 −Z，透视投影平面距离为 2 时填 `d = -2`。 |
| `winX / winY` | 投影平面半宽、半高。 |
| `nearDist / farDist` | 正数，远裁剪距离大于近裁剪距离。 |
| `width / height` | 当前漫游画布的实际像素宽高，光追输出宽度另由 cfg.width 控制。 |
| `viewportX / viewportY / viewportW / viewportH` | 有效视口，左上角为原点。OpenGL 左下角坐标需换算为 `viewportY = height - glY - viewportH`。宽高都填 0 时自动等比居中。 |

### 蒋征昂 · getSceneSnapshot()

返回 `gi::Scene`，将每个 `gi::Mesh` 放入 `scene.objects`。包含当前挡板、展品、墙面、地面和三角化后的自由曲面。保留视野外和被遮挡的几何，它们也能投影或反光。

| 字段 | 填写方式 |
|---|---|
| `objectID / materialID` | 稳定的物体编号、材质编号。每个 Mesh 对应一种材质，多材质模型按材质拆分。 |
| `vertices` | 模型变换后的世界坐标顶点，避免重复变换。 |
| `faces` | 从 0 开始的顶点索引，每 3 个组成一个三角形。 |
| `normals` | 每个顶点一个世界空间单位法线。留空时使用三角形几何法线。 |
| `texCoords` | 每个三角形面角一个 UV，顺序与 faces 一致。无贴图可留空。 |

例如一个四边形有 4 个顶点、2 个三角形，需要 6 份面角 UV。OBJ 有独立纹理索引时，按每个面角的纹理索引取值。

```cpp
mesh.faces     = {0, 1, 2, 0, 2, 3};
mesh.texCoords = {{0,0}, {1,0}, {1,1}, {0,0}, {1,1}, {0,1}};
```

### 唐政宇 · getLightState() 和 getMaterial(int id)

- `getLightState()` 返回 `gi::LightState`。旧版单灯入口，填世界坐标 `position`、线性 RGB `color`、强度 `intensity`。距离衰减分母为 `kc + kl*r + kq*r*r`，无衰减填 `1, 0, 0`。
- `getMaterial(id)` 返回 `gi::Material`。光追按每个不同的 `mesh.materialID` 查询一次。比如绿墙的 objectID 为 40、materialID 为 140，就会调用 `getMaterial(140)`。请保证每个材质编号都能查到。
- 纯色材质填线性 RGB `baseColor`、漫反射系数 `kd`、高光系数 `ks` 和高光指数 `shininess`。无高光填 `ks = 0`。当前不叠加常量环境光 `ka`。
- 贴图材质设 `textureEnabled = true`，填 `texture.width / height / pixels / sRGB`。pixels 为已解码、从上到下排列的 RGB8 字节，共 `宽 × 高 × 3` 字节。普通 sRGB 图片设为 true。采样器会翻转 OBJ 的 V 方向，有效贴图颜色直接替代 baseColor。

## 3. 王语睿 · 返回结果与联调

`gi::onGIKeyPressed` 内部依次调用 [captureFrame](GI.cpp#L709) 和 [startGI](GI.cpp#L623)。组员无需创建 BVH 或发射射线。

| 输出 | 内容 |
|---|---|
| `lastGI.direct` / `GI_direct.bmp` | 直接光照，含阴影、漫反射和高光 |
| `lastGI.combined` / `GI_combined.bmp` | 同机位直接光加一次漫反射回弹 |
| `lastGI.P / normal / indirect / path` / `GI_P.txt` | 观察像素的交点、法线、间接光和一条符合条件的回弹路径 |

两张图的尺寸为 `lastGI.width × lastGI.height`，左上角为原点，数组下标为 `y * lastGI.width + x`。数组保存线性 RGB。普通 8 位显示可对每个通道调用 `gi::displayByte()` 转成 sRGB，避免重复编码。只在窗口显示时设 `cfg.prefix = ""`，同名前缀重复写文件会覆盖上次结果。

**绿墙对照实验**　在调用前设置 `cfg.probeX / probeY` 为白色展板上的输出像素坐标，默认取画面中心。将 `cfg.rightWallID` 设为绿墙的 objectID，仅用于筛选日志路径。固定机位、几何、灯光、采样数与 seed，只把绿墙改成灰墙，两次分别用前缀 `green` 和 `gray`。对比两份日志，确认 P 相同、直接光不变、间接光绿色分量发生变化。若 `lastGI.face == -1`，说明观察像素未命中表面。

**独立自测**　在 VS 的 x64 Native Tools 命令提示符中进入仓库目录，运行以下命令。运行无窗口自测，成功时输出 `PASS`。

```bat
cl /nologo /std:c++17 /utf-8 /EHsc /O2 /DGI_DEMO GI.cpp
GI.exe --no-window
```

### 独立测试窗口（Windows）

在 VS 中打开 GI_Demo.sln，选 Release x64 后按 F5。启动时蓝球表示玻璃网格的位置。按 F 开始后台计算，首次完成后左图显示含玻璃反射和折射的直接光，右图再加一次漫反射回弹。再次按 F 返回预览。空格切换绿墙和灰墙，首次查看另一种墙色的 GI 时单独计算，之后使用缓存。计算时 F 和空格暂时停用。Esc 关闭窗口，已启动的后台任务会继续完成。

**接入玻璃材质**　设置 `material.glass = true` 和 `material.ior = 1.5`。玻璃网格需封闭，三角面朝外，平滑法线也朝外。共用现有 BVH，无需提供球心或半径。参考 [经纬球生成](GI.cpp#L770) 和 [递归着色](GI.cpp#L512)。仅在 `cfg.enableGI` 开启时追踪精确菲涅耳反射与折射，`cfg.maxSpecularDepth` 默认 8。支持空气中互不嵌套的玻璃，直线阴影检测将其视作遮挡，不模拟折射焦散。

[Preview::draw](GI.cpp#L848) 使用 Windows 自带的 OpenGL 兼容接口，CPU 负责计算全部像素。窗口重绘、缩放时直接使用缓存。

| 函数 | 用途 |
|---|---|
| `glClearColor`、`glClear` | 设置留白颜色并清空颜色缓冲区 |
| `glViewport` | 设置居中的显示区域 |
| `glPixelStorei` | 设置 RGB8 数据按 1 字节对齐 |
| `glRasterPos2f` | 将绘制起点放到视口左上角 |
| `glPixelZoom` | 等比缩放，Y 方向取负让首行显示在顶部 |
| `glDrawPixels` | 一次绘制拼好的左右两张图 |

窗口由 Win32 的 `CreateWindowW` 创建。`wglCreateContext`、`wglMakeCurrent`、`wglDeleteContext` 管理 OpenGL 上下文，`SwapBuffers` 将后台画面显示到窗口。以上代码只在 Windows 独立测试模式下启用。

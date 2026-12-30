// 无窗口自检.cpp —— 不打开 GLUT 窗口，直接模拟“按一次 G”并等结果。
//
// 用途：先把 GI.cpp + 接入层 + 数据读取三者跑通，再去改主程序的键盘回调。
// 编译（VS 的 x64 Native Tools 命令提示符，GI.cpp 已在工程里被排除，不要列进来）：
//   cl /nologo /std:c++17 /utf-8 /EHsc /O2 无窗口自检.cpp GIIntegration.cpp GIFrameData.cpp
// 运行：
//   无窗口自检.exe
// 成功时会打印一行 GI 状态，并在当前目录生成 GI_direct.bmp / GI_combined.bmp / GI_P.txt。

#include "GIIntegration.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

int main() {
    giui::Options options;          // 默认：异步、320 宽、32 采样、前缀 GI
    giui::configure(options);

    if (!giui::keyDown('g')) {      // 第一次按下
        std::puts("FAIL: G 键没有被接入层识别");
        return 1;
    }
    // 长按重复 + 未抬起的第二次按下，都不应该再触发或排队。
    giui::keyDown('g', true);
    giui::keyDown('g');
    if (!giui::busy()) {
        std::puts("FAIL: 第一次按键没有开始计算");
        return 1;
    }

    while (giui::busy()) {          // 主线程每帧 poll 一次
        giui::poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    giui::poll();

    std::printf("%s\n", giui::status().c_str());
    if (!giui::error().empty()) return 1;
    if (!giui::hasResult() || !giui::directRGB() || !giui::combinedRGB()) {
        std::puts("FAIL: 没有拿到可显示的图像");
        return 1;
    }

    const int w = giui::resultWidth(), h = giui::resultHeight();
    std::printf("image %dx%d, direct/combined RGB ready\n", w, h);
    const unsigned char* px = giui::combinedRGB();
    const int cx = w / 2, cy = h / 2;
    std::printf("center pixel RGB = (%d, %d, %d)\n",
        px[3 * (cy * w + cx) + 0], px[3 * (cy * w + cx) + 1], px[3 * (cy * w + cx) + 2]);

    // 背景只该出现一次：天空像素必须等于 config.background 单份的 sRGB 值。
    // 多灯相加时若每盏灯都补一遍背景，这里会明显偏亮（这是最常见的多光源 bug）。
    const int bx = w / 2, by = 0;              // 顶行中点，射线朝上打空
    const int r = px[3 * (by * w + bx) + 0], g = px[3 * (by * w + bx) + 1], b = px[3 * (by * w + bx) + 2];
    std::printf("sky pixel RGB = (%d, %d, %d), expect (179, 206, 223)\n", r, g, b);
    if (std::abs(r - 179) > 1 || std::abs(g - 206) > 1 || std::abs(b - 223) > 1) {
        std::puts("FAIL: 背景被叠加了多次（多灯合成时 background 只应算一次）");
        return 1;
    }
    return 0;
}
//（注：内容由AI生成）

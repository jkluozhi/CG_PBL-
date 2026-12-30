// GIIntegration.h —— 主程序唯一需要认识的 GI 接口，不暴露任何 gi:: 类型。
//
// 主程序只需三件事：
//   1) 键盘按下 / 抬起时调用 keyDown() / keyUp()；
//   2) 每帧（idle 或 display 回调）调用 poll()；
//   3) 想显示时用 directRGB() / combinedRGB() 取 RGB8 图，尺寸见 resultWidth/Height。
//
// 灯：本层支持任意盏点光源 + 任意块矩形面光源（面光源展开成点样本），
//     全部在接入层完成，GI.cpp 保持原样不动。
#pragma once

#include <cstdint>
#include <string>

namespace giui {

struct Options {
    int width = 320;              // 光追输出宽度，高度按画布比例推算
    int samples = 32;             // 每个有效表面点的半球采样数
    int maxBounces = 1;           // 0 或 1，当前只支持一次漫反射回弹
    int workers = 0;              // 0 = 按 CPU 核数自动；调试时设 1 便于逐行跟踪
    std::uint32_t seed = 12345;   // 固定 seed，改墙色前后采样方向不变
    std::string prefix = "GI";    // 输出文件前缀；空字符串则只计算、不写文件
    int probeX = -1, probeY = -1; // 观察像素，-1 表示画面中心
    int rightWallID = -1;         // 绿墙 objectID，只用于筛选日志中的回弹路径
    bool asynchronous = true;     // true：后台线程算，漫游不卡；false：按键时同步算完
    int maxLights = 64;           // 展开后的灯数上限（面光源按样本数计入），超出直接报错
};

// 必须在第一次按键前调用一次（也可以在 main 里改完再调用）。
void configure(const Options& options);
const Options& options();

// 键盘。autoRepeat 表示框架报上来的“长按重复”：
//   Win32 → (lParam & (1u << 30)) != 0；GLFW → action == GLFW_REPEAT；GLUT 无此信息，传 false。
// 返回 true 表示这个键已被 GI 消费，调用处可以直接 break / return。
bool keyDown(unsigned char key, bool autoRepeat = false);
void keyUp(unsigned char key);
void resetKeyLatch();             // 万一抬起事件丢失，用来手动解锁

// 主线程每帧调用：收结果、准备显示缓冲、必要时启动排队的那一帧。
void poll();

bool busy();                      // 有任务在算，或有一帧在排队
bool hasResult();                 // 是否已经有可显示的图
std::string status();             // 适合贴到窗口标题或 HUD 上的一行状态
std::string error();              // 最近一次失败原因，没有则为空

int resultWidth();
int resultHeight();
const unsigned char* directRGB();    // RGB8，宽×高×3，第 0 行在最上面；无结果时为 nullptr
const unsigned char* combinedRGB();  // 同上，直接光 + 一次漫反射回弹

void releaseResult();                // 释放图像缓冲（保留状态文字）

} // namespace giui
//（注：内容由AI生成）

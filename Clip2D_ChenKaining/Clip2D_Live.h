#pragma once
// 实时窗口入口：CPU 软件管线算帧，OpenGL/GLUT 只负责窗口、键鼠、二维投影和像素输出。
int clip2dLiveMain(int argc, char** argv, double initialStep);
// 无窗口生成与实时窗口完全相同的帧缓冲（用于验收 / 截图对照），不创建 GLUT 窗口。
int clip2dLiveShot(double step);

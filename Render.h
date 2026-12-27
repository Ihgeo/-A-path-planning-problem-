//功能：将map文件转化为opencv生成的图像，并使用Windows GDI 渲染在图像 img 上叠加一行中文文字。
#ifndef RENDER_H
#define RENDER_H

#include "Map.h"
#include "Explore.h"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <string>
#include <vector>


// 由 Map 生成一张图像。

cv::Mat renderMap(
    const Map& map,
    const Map* view = nullptr,    // 若传入非空指针，则用 view 绘制； 否则直接用 map 的真实状态绘制。
    Pos selected = {-1, -1},      //高亮选中的格子 
    Pos robot = {-1, -1},
    Pos flag = {-1, -1},          
    const std::vector<Pos>& path = {},
    bool blinkOn = true);   

// 在图像 img 上叠加一行中文文字（Windows GDI 渲染）。
void drawOverlayText(cv::Mat& img, const std::string& utf8,
                     int x, int y, int fontPx, const cv::Scalar& color); // (x,y) 为文字左上角，fontPx 为像素字号，color 为文字颜色(BGR)。

#endif // RENDER_H

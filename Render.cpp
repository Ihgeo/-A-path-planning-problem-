#include "Render.h"
#include <opencv2/highgui.hpp>
#include <string>
#include <vector>
#ifdef _WIN32
// 禁止 windows.h 定义 min/max 宏，避免与 std::max/std::min 冲突(C2589)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

// 各种元素对应的 BGR 颜色
namespace {
const cv::Scalar COLOR_FREE(255, 255, 255);      // 白：无障碍
const cv::Scalar COLOR_OBSTACLE(0, 0, 0);        // 黑：有障碍
const cv::Scalar COLOR_UNKNOWN(190, 190, 190);   // 灰：未知
const cv::Scalar COLOR_START(230, 200, 63);      // 青：起点
const cv::Scalar COLOR_GOAL(64, 180, 70);        // 绿：终点/旗帜
const cv::Scalar COLOR_CUSTOM(200, 96, 160);     // 紫：自定义
const cv::Scalar COLOR_BORDER(200, 200, 200);    // 格线
const cv::Scalar COLOR_SELECT(0, 0, 255);        // 红：选中
const cv::Scalar COLOR_ROBOT(255, 0, 0);         // 蓝：机器人
const cv::Scalar COLOR_FLAG(0, 255, 0);          // 绿：旗帜
const cv::Scalar COLOR_PATH(0, 200, 255);        // 橙：路径
}

cv::Mat renderMap(const Map& map, const Map* view, Pos selected,
                  Pos robot, Pos flag, const std::vector<Pos>& path,
                  bool blinkOn) {
    int R = map.rows(), C = map.cols();
    int cell = CELL_PIXEL;   

    // 图像尺寸：四周留 2 格边距，用于画边框/编号
    int pad = cell;   // 上下左右各留一格作为边距
    int W = C * cell + pad * 2;
    int H = R * cell + pad * 2;
    cv::Mat img(H, W, CV_8UC3, cv::Scalar(230, 230, 230));

    for (int r = 0; r < R; ++r) {
        for (int c = 0; c < C; ++c) {
            CellState st;
            if (view)
                st = view->at(r, c);
            else
                st = map.at(r, c);

            cv::Scalar color = COLOR_FREE;        //默认无障碍
            if (st == CellState::OBSTACLE) color = COLOR_OBSTACLE;
            else if (st == CellState::UNKNOWN) color = COLOR_UNKNOWN;
            else if (st == CellState::START) color = COLOR_START;
            else if (st == CellState::GOAL) color = COLOR_GOAL;
            else if (st == CellState::CUSTOM) color = COLOR_CUSTOM;

            //修改颜色
            int x0 = pad + c * cell, y0 = pad + r * cell;
            cv::rectangle(img, cv::Rect(x0, y0, cell, cell), color, cv::FILLED);
            cv::rectangle(img, cv::Rect(x0, y0, cell, cell), COLOR_BORDER, 1);
        }
    }

    // 在格子上叠加路径，旗帜和机器人，保证机器人在最上方
    for (auto p : path) {
        int x0 = pad + p.second * cell + cell / 2;
        int y0 = pad + p.first * cell + cell / 2;
        cv::circle(img, cv::Point(x0, y0), cell / 2 - 2, COLOR_PATH, cv::FILLED);
    }

    if (flag.first >= 0) {
        int x0 = pad + flag.second * cell + cell / 2;
        int y0 = pad + flag.first * cell + cell / 2;
        cv::circle(img, cv::Point(x0, y0), cell / 2, COLOR_FLAG, cv::FILLED);
        cv::circle(img, cv::Point(x0, y0), cell / 2, cv::Scalar(0, 0, 0), 1);
    }

    if (robot.first >= 0) {
        int x0 = pad + robot.second * cell + cell / 2;
        int y0 = pad + robot.first * cell + cell / 2;
        cv::circle(img, cv::Point(x0, y0), cell / 2 - 1, COLOR_ROBOT, cv::FILLED);
        cv::circle(img, cv::Point(x0, y0), cell / 2 - 1, cv::Scalar(0, 0, 0), 1);
    }

    // 选中格闪烁高亮边框
    if (selected.first >= 0 && blinkOn) {
        int x0 = pad + selected.second * cell;
        int y0 = pad + selected.first * cell;
        cv::rectangle(img, cv::Rect(x0, y0, cell, cell), COLOR_SELECT, 2);
    }

    return img;
}


// =====================================================================
// drawOverlayText: 在图像上叠加一行中文文字
// (CreateFontW + DrawTextW) 把中文渲染成一块
// 以 RGB(255,0,255)品红为透明键的位图，再合成到，cv::Mat 上，实现透明背景的文字提示。（虽然我发现这个很丑）
// 借助windows的GDI功能，渲染中文，再贴到Opencv生成的图片上
// ---------------------------------------------------------------------
void drawOverlayText(cv::Mat& img, const std::string& utf8,
                     int x, int y, int fontPx, const cv::Scalar& color) {
    if (img.empty())
        return;
#ifdef _WIN32
    int wlen = MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(),
                                   (int)utf8.size(), NULL, 0);    // UTF-8 转 windows内部用的UTF-16，返回转换后所需要的宽字符
    if (wlen <= 0)
        return;
    std::vector<wchar_t> wbuf(wlen + 1, 0);
    MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), (int)utf8.size(),
                        wbuf.data(), wlen);
    const wchar_t* wstr = wbuf.data();

    HDC screen = GetDC(NULL);     //画布与字体
    if (!screen)
        return;
    HDC mem = CreateCompatibleDC(screen);
    if (!mem) { ReleaseDC(NULL, screen); return; }

    HFONT hFont = CreateFontW(-fontPx, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                              DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                              CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                              DEFAULT_PITCH, L"Microsoft YaHei");  //微软雅黑字体
    if (!hFont) { DeleteDC(mem); ReleaseDC(NULL, screen); return; }
    HFONT oldFont = (HFONT)SelectObject(mem, hFont);

   
    RECT rc = {0, 0, 0, 0};
    DrawTextW(mem, wstr, -1, &rc, DT_CALCRECT | DT_SINGLELINE | DT_NOPREFIX); // 测量文字宽高
    int tw = rc.right - rc.left, th = rc.bottom - rc.top;
    if (tw <= 0 || th <= 0) {
        SelectObject(mem, oldFont); DeleteObject(hFont);
        DeleteDC(mem); ReleaseDC(NULL, screen); return;
    }

    // 创建顶向上(top-down) 32 位 BGRX 位图
    BITMAPINFO bmi = {};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = tw;
    bmi.bmiHeader.biHeight = -th;          // 负值表示顶向上
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    void* bits = NULL;
    HBITMAP hbm = CreateDIBSection(mem, &bmi, DIB_RGB_COLORS, &bits, NULL, 0);
    if (!hbm || !bits) {
        SelectObject(mem, oldFont); DeleteObject(hFont);
        DeleteDC(mem); ReleaseDC(NULL, screen); return;
    }
    HGDIOBJ oldBmp = SelectObject(mem, hbm);


    RECT bgrc = {0, 0, tw, th};
    HBRUSH key = CreateSolidBrush(RGB(255, 0, 255));     // 用品红 RGB(255,0,255) 填充负面作为透明键
    FillRect(mem, &bgrc, key);
    DeleteObject(key);

    SetBkMode(mem, TRANSPARENT);
    // color 是 BGR，GDI 需 RGB 顺序
    SetTextColor(mem, RGB((int)color[2], (int)color[1], (int)color[0]));
    RECT tr = {0, 0, tw, th};
    DrawTextW(mem, wstr, -1, &tr,
              DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
    GdiFlush();

    // 转 cv::Mat
    cv::Mat dib(th, tw, CV_8UC4, bits, cv::Mat::AUTO_STEP);   // BGRA
    cv::Mat bgr;
    cv::cvtColor(dib, bgr, cv::COLOR_BGRA2BGR);               // BGRA -> BGR

    // 合成：只把非品红像素(即文字)拷贴到图像上
    for (int row = 0; row < th; ++row) {
        int iy = y + row;
        if (iy < 0 || iy >= img.rows)
            continue;
        cv::Vec3b* dst = img.ptr<cv::Vec3b>(iy);
        const cv::Vec3b* src = bgr.ptr<cv::Vec3b>(row);
        for (int col = 0; col < tw; ++col) {
            int ix = x + col;
            if (ix < 0 || ix >= img.cols)
                continue;
            const cv::Vec3b& p = src[col];
            if (p[0] == 255 && p[1] == 0 && p[2] == 255)
                continue;   // 跳过透明键像素
            dst[ix] = p;
        }
    }

    SelectObject(mem, oldBmp); DeleteObject(hbm);
    SelectObject(mem, oldFont); DeleteObject(hFont);
    DeleteDC(mem); ReleaseDC(NULL, screen);
#else
    (void)utf8; (void)x; (void)y; (void)fontPx; (void)color;
#endif
}

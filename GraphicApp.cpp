// =====================================================================
// 地图综合系统 
// =====================================================================
// 必须先定义 NOMINMAX，避免 windows.h 的 min/max 宏破坏 std::min/std::max
// （否则会报 C2589 / E0040，见 drawRoundedFill 中的 std::min）。
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#endif
// =====================================================================
#include "GraphicApp.h"
#include "Render.h"
#include "AppUtil.h"
#include "Map.h"
#include "Explore.h"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <string>
#include <vector>
#include <chrono>
#include <algorithm>

namespace {     //代替stastic修饰“全局变量”，可以修饰struct等

// ===================== 布局常量 =====================
const int WIN_W = 1280;   // 窗口宽
const int WIN_H = 860;    // 窗口高
const int TOP_H = 66;     // 顶栏高
const int BOT_H = 42;     // 底栏高
const int SIDE_W = 212;   // 左栏宽
const int PAD  = 10;      // 内边距
const int CORNER = 10;    // 圆角半径(像素)

// ---------- 配色 ----------
inline cv::Scalar C_BG()        { return cv::Scalar(48, 52, 60); }      // 窗口背景 深灰蓝
inline cv::Scalar C_HEADER()    { return cv::Scalar(34, 37, 45); }      // 顶栏
inline cv::Scalar C_PANEL()     { return cv::Scalar(43, 47, 55); }      // 左栏面板
inline cv::Scalar C_BTN()       { return cv::Scalar(64, 70, 82); }      // 普通按钮
inline cv::Scalar C_BTN_HI()    { return cv::Scalar(79, 86, 100); }     // 按钮高亮
inline cv::Scalar C_ACC()       { return cv::Scalar(244, 176, 107); }   // 强调色(青蓝)
inline cv::Scalar C_ACC_DARK()  { return cv::Scalar(28, 46, 76); }      // 强调色上的深字
inline cv::Scalar C_TEXT()      { return cv::Scalar(236, 239, 243); }   // 主文字(近白)
inline cv::Scalar C_TEXT_DIM()  { return cv::Scalar(152, 160, 171); }   // 次要文字
inline cv::Scalar C_BORDER()    { return cv::Scalar(96, 104, 118); }    // 边框
inline cv::Scalar C_FRAME()     { return cv::Scalar(62, 66, 74); }      // 画布外框
//opencv使用的是BGR,另外，这里使用内联函数，每次用到时不担心某些 OpenCV 版本不接受全局对象初始化顺序

enum Mode {
    MODE_CREATE = 0,    //create,创建地图
    MODE_EDIT   = 1,    //edit,编辑地图
    MODE_MANUAL = 2,    //manual，手动探索
    MODE_AUTO   = 3,    //auto，自动探索
    MODE_PATH   = 4,    //path，路径
    MODE_EXIT   = 5     //exit,退出程序
};

// 编辑画笔种类,匿名枚举
enum {
    BRUSH_OBSTACLE = 1,   // obstacle设障碍
    BRUSH_ERASE    = 2,   // erase清除
    BRUSH_START    = 3,   // start起点
    BRUSH_GOAL     = 4,   // goal终点/旗帜
    BRUSH_CUSTOM   = 5    // costum自定义格子
};

//按钮
struct Btn {
    cv::Rect rect;         //按钮判定区
    std::string label;     //按钮标签
    int id = 0;            //对应编号
};

struct AppState {
    Mode mode = MODE_CREATE;
    Map map;                            //地图对象
    Map view;                           //可见地图对象
    Pos selected = {0, 0};              //所选格子
    Pos robot = {-1, -1};               //机器人所在点
    Pos flag  = {-1, -1};               //旗帜所在点
    int  vision = 1;                    //视野
    double ratio = 0.25;                //随机地图的障碍比例
    std::vector<Pos> path;              //寻路路径（动态数组，点集）
    bool hasPath = false;               
    size_t pathIdx = 0;                 //动画播放到第pathIdx个点

    cv::Rect canvas;                    //矩形画布区域
    int cellFit = 12;                   //
    int ox = 0, oy = 0;
    int drawW = 0, drawH = 0;

    std::vector<Btn> topTabs;           //顶部按钮
    std::vector<Btn> sideTools;         //侧边按钮

    int  clickBtn = -1;
    bool btnIsTop = false;        //所点按钮
    bool clickCanvas = false;          // 刚点了画布哪格
    Pos  canvasCell = {-1, -1};            

    int  brush = BRUSH_OBSTACLE;        //画笔
    std::string status = "就绪";         //状态栏文字
    std::string defFile;        
    std::string curFile;           //默认文件，当前文件

    // ---- 窗口内文件名输入框状态 ----
    bool inputActive = false;
    std::string inputBuf;
    std::string inputTitle;
    int  inputAction = 0;                // 0=保存 1=载入
};

const char* WIN = "地图综合系统";

// ===================== 小工具 =====================

// 数一个中文字符串实际有几个UTF-8 中文字符
int utf8Len(const std::string& s) {
    int n = 0;
    for (unsigned char c : s)
        if ((c & 0xC0) != 0x80) ++n;
    return n;
}

// 画一个圆角填充矩形，两个矩形 + 四个角上的圆，四个参数（图像，位置，颜色，圆角半径）
void drawRoundedFill(cv::Mat& img, const cv::Rect& r, const cv::Scalar& color, int rad) {
    if (r.width <= 0 || r.height <= 0) return;
    int rr = std::min(rad, std::min(r.width / 2, r.height / 2));  //如果没定义 NOMINMAX，这段就会报 C2589。
    cv::rectangle(img, cv::Rect(r.x + rr, r.y, r.width - 2 * rr, r.height), color, cv::FILLED);
    cv::rectangle(img, cv::Rect(r.x, r.y + rr, r.width, r.height - 2 * rr), color, cv::FILLED);
    cv::circle(img, cv::Point(r.x + rr, r.y + rr), rr, color, cv::FILLED);
    cv::circle(img, cv::Point(r.x + r.width - rr - 1, r.y + rr), rr, color, cv::FILLED);
    cv::circle(img, cv::Point(r.x + rr, r.y + r.height - rr - 1), rr, color, cv::FILLED);
    cv::circle(img, cv::Point(r.x + r.width - rr - 1, r.y + r.height - rr - 1), rr, color, cv::FILLED);
}

// 把文字水平/垂直居中画在矩形 r 内
void drawCenteredText(cv::Mat& img, const std::string& label, const cv::Rect& r, int font,
                      const cv::Scalar& color) {
    int gl = utf8Len(label);
    int est = gl * font + 6;
    int tx = r.x + (r.width - est) / 2;
    if (tx < r.x + 6) tx = r.x + 6;
    drawOverlayText(img, label, tx, r.y + (r.height - font) / 2, font, color);
}

// 画一个圆角卡片按钮(带 2px 描边 + 中文居中文字)
void drawButtonCard(cv::Mat& img, const cv::Rect& r, int font,
                    const cv::Scalar& face, const cv::Scalar& border,
                    const cv::Scalar& textColor, const std::string& label) {
    drawRoundedFill(img, r, border, CORNER);                     // 边框层
    cv::Rect in(r.x + 2, r.y + 2, r.width - 4, r.height - 4);
    drawRoundedFill(img, in, face, CORNER);                      // 面层
    drawCenteredText(img, label, in, font, textColor);
}

// placeMarker：放置“唯一”标记(起点/终点)，先清除地图上原有的同类标记
void placeMarker(Map& m, Pos cell, CellState st) {
    if (st != CellState::START && st != CellState::GOAL)
        return;
    for (int r = 0; r < m.rows(); ++r)
        for (int c = 0; c < m.cols(); ++c)
            if (m.at(r, c) == st)
                m.set(r, c, CellState::FREE);  // 先清掉所有同类标记
    if (m.inBounds(cell.first, cell.second))
        m.set(cell.first, cell.second, st);     // 再放到目标格
}

// resolveStartFlag：优先用地图上标注的 START/GOAL；否则自动选一对相连格
void resolveStartFlag(const Map& m, Pos& start, Pos& flag) {
    start = {-1, -1};
    flag  = {-1, -1};
    for (int r = 0; r < m.rows(); ++r) {
        for (int c = 0; c < m.cols(); ++c) {
            if (m.at(r, c) == CellState::START && start.first < 0)
                start = {r, c};
            if (m.at(r, c) == CellState::GOAL && flag.first < 0)
                flag = {r, c};      // 地图没标就用自动选的
        }
    }
    if (start.first < 0 || flag.first < 0)
        chooseStartFlag(m, start, flag);
}

// ===================== 地图布局 =====================
cv::Rect computeCanvas() {
    return cv::Rect(SIDE_W + PAD, TOP_H + PAD,
                    WIN_W - SIDE_W - 2 * PAD, WIN_H - TOP_H - BOT_H - 2 * PAD);//计算并返回中间画布区域
}

void layoutMap(AppState& s) {
    int R = s.map.rows(), C = s.map.cols();
    int cw = s.canvas.width, ch = s.canvas.height;
    int cell = (cw / C < ch / R) ? (cw / C) : (ch / R);
    if (cell < 5) cell = 5;
    s.cellFit = cell;
    s.drawW = C * cell;
    s.drawH = R * cell;
    s.ox = s.canvas.x + (cw - s.drawW) / 2;
    s.oy = s.canvas.y + (ch - s.drawH) / 2;    //放置地图
}

//鼠标像素坐标 -> 地图格子坐标的换算：用"像素除以每格像素"得到行列，返回 {-1,-1} 表示"没点到格子上"。
Pos canvasToCell(const AppState& s, int x, int y) {
    int c = (x - s.ox) / s.cellFit;
    int r = (y - s.oy) / s.cellFit;
    if (r >= 0 && c >= 0 && r < s.map.rows() && c < s.map.cols())
        return {r, c};
    return {-1, -1};
}

// ===================== 模式描述 =====================
std::string modeName(Mode m) {
    switch (m) {
        case MODE_CREATE: return "地图创建";
        case MODE_EDIT:   return "地图编辑";
        case MODE_MANUAL: return "手动探索";
        case MODE_AUTO:   return "自动探索";
        case MODE_PATH:   return "路径规划";
        default:          return "";
    }
}
std::string modeDesc(Mode m) {
    switch (m) {
        case MODE_CREATE: return "选择比例 → 随机生成";
        case MODE_EDIT:   return "点格子设障碍/清除/标记";
        case MODE_MANUAL: return "WASD 移动，探索未知";
        case MODE_AUTO:   return "规划路径并自动演示";
        case MODE_PATH:   return "点格子设置终点并求路径";
        default:          return "";
    }
}

// ===================== 按钮定义 =====================
//把六个标签等宽排成一行，id 就等于标签的下标（0~5），正好和 Mode 对应。
void buildTopTabs(AppState& s) {
    s.topTabs.clear();
    const char* names[6] = {"地图创建", "地图编辑", "手动探索",
                            "自动探索", "路径规划", "退出"};
    int n = 6;
    int tsx = 258;
    int tabW = (WIN_W - tsx - 14) / n;
    int tabH = 46;
    int ty = (TOP_H - tabH) / 2;
    for (int i = 0; i < n; ++i) {
        Btn b;
        b.rect = cv::Rect(tsx + i * tabW, ty, tabW - 8, tabH);
        b.label = names[i];
        b.id = i;
        s.topTabs.push_back(b);
    }
}

//每种模式最主要的功能按钮
bool isPrimaryTool(int id) {
    return id == 101 || id == 401 || id == 501;
}

//捕捉s的模式，根据当前模式生成左侧按钮
void buildSideTools(AppState& s) {
    s.sideTools.clear();   
    struct D { const char* label; int id; };
    std::vector<D> defs;
    switch (s.mode) {
        case MODE_CREATE:
            defs = {{"障碍比例: 10%", 111}, {"障碍比例: 25%", 112},
                    {"障碍比例: 50%", 113}, {"障碍比例: 75%", 114},
                    {"随机生成地图", 101},
                    {"保存地图", 102}, {"载入地图", 103}, {"全部清除", 104}};
            break;
        case MODE_EDIT:
            defs = {{"设为障碍", 201}, {"清除障碍", 202}, {"设定起点", 203},
                    {"设定终点", 204}, {"自定义标注", 205}, {"保存地图", 206}};
            break;
        case MODE_MANUAL:
            defs = {{"视野加大", 301}, {"视野减小", 302}};
            break;
        case MODE_AUTO:
            defs = {{"开始探索", 401}, {"视野加大", 402}, {"视野减小", 403}};
            break;
        case MODE_PATH:
            defs = {{"计算最短路径", 501}};
            break;
        default:
            break;
    }
    int bw = SIDE_W - 30;
    int bh = 46;
    int gap = 14;
    int x = 12;
    int y = TOP_H + PAD + 74;
    for (auto& d : defs) {
        Btn b;
        b.rect = cv::Rect(x, y, bw, bh);
        b.label = d.label;
        b.id = d.id;
        s.sideTools.push_back(b);
        y += bh + gap;
    }
}
//每个按钮的 id：创建模式是 111~114（障碍比例）、101（生成）、102/103（保存/载入）、104（清除）
// 编辑模式是 201~206；手动 301/302；自动 401~403；路径 501。

// ===================== 鼠标回调 =====================
void onMouse(int event, int x, int y, int /*flags*/, void* userdata) {
    AppState* s = static_cast<AppState*>(userdata);
    if (event != cv::EVENT_LBUTTONDOWN)    // 只关心"左键按下"
        return;
    if (s->inputActive)
        return;                          // 输入框打开时忽略其它点击
    for (const auto& b : s->topTabs) {
        if (b.rect.contains(cv::Point(x, y))) {
            s->clickBtn = b.id;
            s->btnIsTop = true;
            return;
        }
    }
    for (const auto& b : s->sideTools) {
        if (b.rect.contains(cv::Point(x, y))) {
            s->clickBtn = b.id;
            s->btnIsTop = false;
            return;
        }
    }
    if (s->canvas.contains(cv::Point(x, y))) {
        s->clickCanvas = true;
        s->canvasCell = canvasToCell(*s, x, y);
    }    //把点了哪个控件记进 AppState
}

// ===================== 各面板绘制 =====================
void drawHeader(AppState& s, cv::Mat& img) {  //顶栏
    cv::rectangle(img, cv::Rect(0, 0, WIN_W, TOP_H), C_HEADER(), cv::FILLED);
    drawOverlayText(img, "地图综合系统", 20, 8, 28, C_ACC());
    drawOverlayText(img, "2026 程序设计综合设计", 22, 42, 13, C_TEXT_DIM());
    for (const auto& b : s.topTabs) {
        bool active = ((int)s.mode == b.id);
        if (active)
            drawButtonCard(img, b.rect, 19, C_ACC(), C_ACC_DARK(), C_ACC_DARK(), b.label);
        else
            drawButtonCard(img, b.rect, 19, C_BTN(), C_BORDER(), C_TEXT(), b.label);
    }
}

void drawLegend(cv::Mat& img, int y0) {    //图例
    struct L { const char* n; cv::Scalar c; };
    L leg[] = {
        {"无障碍", cv::Scalar(255, 255, 255)},
        {"障碍",   cv::Scalar(0, 0, 0)},
        {"未知",   cv::Scalar(190, 190, 190)},
        {"起点",   cv::Scalar(230, 200, 63)},
        {"终点/旗", cv::Scalar(64, 180, 70)},
        {"自定义", cv::Scalar(200, 96, 160)},
        {"路径",   cv::Scalar(0, 200, 255)},
        {"机器人", cv::Scalar(255, 0, 0)},
    };
    int colW = SIDE_W / 2;
    int sw = 16, font = 14;
    for (int i = 0; i < 8; ++i) {
        int col = i / 4, row = i % 4;
        int x = 16 + col * colW;
        int y = y0 + row * 27;
        cv::rectangle(img, cv::Rect(x, y, sw, sw), leg[i].c, cv::FILLED);
        cv::rectangle(img, cv::Rect(x, y, sw, sw), C_BORDER(), 1);
        drawOverlayText(img, leg[i].n, x + sw + 5, y - 2, font, C_TEXT());
    }
}

void drawSidebar(AppState& s, cv::Mat& img) {   //左栏
    cv::Rect panel(0, TOP_H + PAD, SIDE_W, WIN_H - TOP_H - BOT_H - 2 * PAD);
    drawRoundedFill(img, panel, C_PANEL(), CORNER);
    drawOverlayText(img, modeName(s.mode), 16, panel.y + 18, 24, C_TEXT());
    cv::rectangle(img, cv::Rect(14, panel.y + 16, 4, 26), C_ACC(), cv::FILLED);
    drawOverlayText(img, modeDesc(s.mode), 16, panel.y + 52, 14, C_TEXT_DIM());
    for (const auto& b : s.sideTools) {
        bool prim = isPrimaryTool(b.id);
        if (prim)
            drawButtonCard(img, b.rect, 17, C_ACC(), C_ACC_DARK(), C_ACC_DARK(), b.label);
        else if (b.id >= 111 && b.id <= 114)
            drawButtonCard(img, b.rect, 16, C_BTN(), C_BORDER(), C_TEXT(), b.label);
        else
            drawButtonCard(img, b.rect, 17, C_BTN_HI(), C_BORDER(), C_TEXT(), b.label);
    }
    // 底部图例(两列,4行)
    drawOverlayText(img, "图例", 16, panel.y + panel.height - 4 * 27 - 22, 14, C_TEXT_DIM());
    drawLegend(img, panel.y + panel.height - 4 * 27);
}

void drawStatus(AppState& s, cv::Mat& img) {  //底栏
    cv::rectangle(img, cv::Rect(0, WIN_H - BOT_H, WIN_W, BOT_H), C_HEADER(), cv::FILLED);
    drawOverlayText(img, s.status, 16, WIN_H - BOT_H + 9, 16, C_TEXT());
}

// ===================== 窗口内输入框 =====================
// 在窗口中央绘制一个文件名输入对话框。OpenCV 没有原生文本框,
// 这里用键盘事件手动维护 inputBuf,直接画在窗口上。
void drawInputDialog(AppState& s, cv::Mat& img) {  
    int dw = 560, dh = 180;
    int dx = (WIN_W - dw) / 2, dy = (WIN_H - dh) / 2 - 30;
    // 遮罩(淡黑)
    cv::rectangle(img, cv::Rect(0, 0, WIN_W, WIN_H), cv::Scalar(20, 20, 20), cv::FILLED);
    // 对话框面板
    drawRoundedFill(img, cv::Rect(dx, dy, dw, dh), C_PANEL(), CORNER);
    drawRoundedFill(img, cv::Rect(dx, dy, dw, 44), C_HEADER(), CORNER);
    drawOverlayText(img, s.inputTitle, dx + 18, dy + 10, 22, C_ACC());
    // 输入框
    cv::Rect box(dx + 18, dy + 62, dw - 36, 46);
    drawRoundedFill(img, box, cv::Scalar(20, 22, 28), 6);
    drawRoundedFill(img, cv::Rect(box.x, box.y, box.width, 2), C_ACC(), 1);
    std::string shown = s.inputBuf;
    // 简单截断以免溢出
    if ((int)shown.size() > 56)
        shown = shown.substr(shown.size() - 56);
    drawOverlayText(img, shown, box.x + 10, box.y + (box.height - 22) / 2, 22, C_TEXT_DIM());
    // 提示
    drawOverlayText(img, "回车确认    ESC 取消    Backspace 删除", dx + 18, dy + 130, 16, C_TEXT_DIM());
}

// 处理输入框按键
void handleInputKey(AppState& s, int key) {
    int lo = key & 0xFF;
    if (lo == 27) {                       // ESC 取消
        s.inputActive = false;
        s.status = "已取消输入";
        return;
    }
    if (lo == 13) {                       // 回车确认
        s.inputActive = false;
        std::string f = s.inputBuf.empty() ? s.defFile : s.inputBuf;
        if (s.inputAction == 0) {         // 保存
            if (s.map.saveToFile(f)) { s.curFile = f; s.status = "已保存到 " + f; }
            else s.status = "保存失败: " + f;
        } else {                          // 载入
            Map mm;
            if (mm.loadFromFile(f)) {
                s.map = mm;
                s.curFile = f;
                layoutMap(s);
                s.status = "已载入 " + f;
            } else {
                s.status = "载入失败: " + f;
            }
        }
        return;
    }
    if (lo == 8) {                        // Backspace
        if (!s.inputBuf.empty())
            s.inputBuf.pop_back();
        return;
    }
    if (lo >= 32 && lo <= 126) {          // 可打印 ASCII 字符
        s.inputBuf.push_back((char)lo);
        return;
    }
}

// 开始一个输入框
void openInput(AppState& s, int action) {
    s.inputAction = action;
    s.inputTitle = (action == 0) ? "保存地图 —— 输入文件名" : "载入地图 —— 输入文件名";
    s.inputBuf = s.curFile;    // 初始显示当前文件名，可直接改
    s.inputActive = true;
}

// ===================== 模式切换 =====================
void enterMode(AppState& s, Mode m) {
    s.mode = m;
    s.clickBtn = -1;
    s.clickCanvas = false;    // 清掉遗留的点击标记
    s.path.clear();
    s.hasPath = false;
    s.pathIdx = 0;

    switch (m) {
        case MODE_CREATE:
            if (s.map.rows() <= 0) s.map = Map(64, 64);
            s.robot = {-1, -1};
            s.flag  = {-1, -1};
            s.status = "先选左侧“障碍比例”，再点“随机生成地图”";
            break;
        case MODE_EDIT:
            if (s.map.rows() <= 0) {
                Map mm;
                if (!loadMapOrWarn(mm, s.defFile)) mm = Map(64, 64);
                s.map = mm;
            }
            s.brush = BRUSH_OBSTACLE;
            s.robot = {-1, -1};
            s.flag  = {-1, -1};
            s.status = "选左侧画笔(障碍/清除/起点/终点/自定义)，点中间画布绘制";
            break;
        case MODE_MANUAL:
        case MODE_AUTO: {
            Map real = s.map;             // 使用当前内存中的地图(含编辑与标注)
            if (real.rows() <= 0) real = Map(64, 64);
            s.map = real;
            Map v(real.rows(), real.cols());
            for (int r = 0; r < v.rows(); ++r)
                for (int c = 0; c < v.cols(); ++c)
                    v.set(r, c, CellState::UNKNOWN);
            s.view = v;
            Pos start, fl;
            resolveStartFlag(real, start, fl);
            s.robot = start;
            s.flag  = (m == MODE_AUTO) ? fl : Pos{-1, -1};
            s.vision = 1;
            s.status = "机器人(蓝)已在起点；手动用 WASD 移动，自动点“开始探索”";
            break;
        }
        case MODE_PATH: {
            Map real = s.map;
            if (real.rows() <= 0) real = Map(64, 64);
            s.map = real;
            Pos start, fl;
            resolveStartFlag(real, start, fl);
            s.robot = start;
            s.flag  = fl;
            s.status = "点中间画布上的非障碍格可自定义终点，再点“计算最短路径”";
            break;
        }
        default:
            break;
    }
    layoutMap(s);
    buildSideTools(s);
}//?	每次切模式最后都 layoutMap（适配画布）和 buildSideTools（换左侧按钮）。

} // namespace结束

// ===================== 主循环 =====================
void runGraphicApp(const std::string& defaultMap) {
    AppState st;
    st.defFile = defaultMap;
    st.curFile = defaultMap;        // 当前地图文件(保存/载入默认值)
    st.map = Map(64, 64);
    st.canvas = computeCanvas();
    buildTopTabs(st);
    enterMode(st, MODE_CREATE); // 初始进入"地图创建"模式

    cv::namedWindow(WIN, cv::WINDOW_NORMAL);// 创建窗口
    cv::setMouseCallback(WIN, onMouse, &st);// 绑定鼠标回调

    bool running = true;
    bool blinkOn = false;
    auto blinkStart = std::chrono::steady_clock::now();

//主界面进入循环
    while (running) {
        // 用户点窗口右上角“X”关闭窗口时,窗口已不可见;及时结束避免空转
        if (cv::getWindowProperty(WIN, cv::WND_PROP_VISIBLE) < 1) {
            running = false;
            break;
        }
        auto now = std::chrono::steady_clock::now(); // 计算"选中格是否闪烁"
        blinkOn = (std::chrono::duration_cast<std::chrono::milliseconds>(
                       now - blinkStart).count() / 400) % 2 == 0;
        if (st.clickCanvas || st.clickBtn >= 0)
            blinkStart = now;

        // ---- 整窗背景 ----
        cv::Mat canvasImg(WIN_H, WIN_W, CV_8UC3, C_BG());

        // ---- 中央地图 ----
        const Map* viewPtr = (st.mode == MODE_MANUAL || st.mode == MODE_AUTO)
                                 ? &st.view : nullptr;
        cv::Mat mapImg = renderMap(st.map, viewPtr, st.selected, st.robot,
                                   st.flag, st.path, blinkOn);
        cv::resize(mapImg, mapImg, cv::Size(st.drawW, st.drawH));
        cv::Rect frm(st.ox - 5, st.oy - 5, st.drawW + 10, st.drawH + 10);
        drawRoundedFill(canvasImg, frm, C_FRAME(), CORNER);
        cv::Mat roi = canvasImg(cv::Rect(st.ox, st.oy, st.drawW, st.drawH));
        mapImg.copyTo(roi);

        // ---- 顶栏 / 左栏 / 底栏 ----
        drawHeader(st, canvasImg);
        drawSidebar(st, canvasImg);
        drawStatus(st, canvasImg);

        // ---- 若有输入框则绘制在最上层 ----
        if (st.inputActive)
            drawInputDialog(st, canvasImg);

        cv::imshow(WIN, canvasImg);
        int key = cv::waitKey(20);

        // ---- 输入框激活时只处理输入框按键 ----
        if (st.inputActive) {
            handleInputKey(st, key);
            continue;
        }

        // ---- 按钮点击 ----
        if (st.clickBtn >= 0) {
            int id = st.clickBtn;
            bool isTop = st.btnIsTop;
            st.clickBtn = -1;
            if (isTop) {
                if (id == MODE_EXIT) { running = false; break; }
                enterMode(st, (Mode)id);
                continue;
            }
            switch (id) {
                case 111: st.ratio = 0.10; st.status = "障碍比例=10%";
                          break;
                case 112: st.ratio = 0.25; st.status = "障碍比例=25%";
                          break;
                case 113: st.ratio = 0.50; st.status = "障碍比例=50%";
                          break;
                case 114: st.ratio = 0.75; st.status = "障碍比例=75%";
                          break;
                case 101: {
                    // 每次“随机生成”都用一个随时间变化的种子，保证每次地图都不同
                    unsigned seed = (unsigned)std::chrono::steady_clock::now()
                                        .time_since_epoch().count();
                    st.map.generateRandom(st.ratio, seed);
                    st.status = "已按 " + std::to_string((int)(st.ratio * 100)) +
                                "% 生成随机地图";
                    break; }
                case 102: openInput(st, 0);   // 打开“保存”输入框
                          break;
                case 103: openInput(st, 1);   // 打开“载入”输入框
                          break;
                case 104: for (int r = 0; r < st.map.rows(); ++r)
                              for (int c = 0; c < st.map.cols(); ++c)
                                  st.map.set(r, c, CellState::FREE);
                          st.status = "已将整个地图设为无障碍";
                          break;
                case 201: st.brush = BRUSH_OBSTACLE;
                          st.status = "画笔=设障碍，点画布绘制";
                          break;
                case 202: st.brush = BRUSH_ERASE;
                          st.status = "画笔=清除障碍";
                          break;
                case 203: st.brush = BRUSH_START;
                          st.status = "画笔=起点，点画布设定起点";
                          break;
                case 204: st.brush = BRUSH_GOAL;
                          st.status = "画笔=终点，点画布设定终点/旗帜";
                          break;
                case 205: st.brush = BRUSH_CUSTOM;
                          st.status = "画笔=自定义，点画布标注自定义格子";
                          break;
                case 206: openInput(st, 0);   // 编辑模式的“保存”
                          break;
                case 301:
                case 402: st.vision++; st.status = "视野=" + std::to_string(st.vision);
                          break;
                case 302:
                case 403: if (st.vision > 1) st.vision--;
                          st.status = "视野=" + std::to_string(st.vision);
                          break;
                case 401: {
                    std::vector<Pos> p = planAutoExplore(st.map, st.view, st.robot, st.flag, st.vision);
                    if (p.empty()) st.status = "自动探索无法到达终点";
                    else { st.path = p; st.hasPath = true; st.pathIdx = 0;
                           st.status = "自动探索路径已规划，正在演示"; }
                    break; }
                case 501: {
                    std::vector<Pos> p = planShortestPath(st.map, st.robot, st.flag);
                    if (p.empty()) st.status = "无可达路径";
                    else { st.path = p; st.hasPath = true; st.pathIdx = 0;
                           st.status = "最短路径长度=" + std::to_string((int)p.size()); }
                    break; }
                default: break;
            }
            continue;
        }

        // ---- 画布点击 ----
        if (st.clickCanvas) {
            Pos cell = st.canvasCell;
            st.clickCanvas = false;
            if (cell.first >= 0) {
                if (st.mode == MODE_EDIT) {
                    st.selected = cell;
                    if (st.brush == BRUSH_OBSTACLE)
                        st.map.set(cell.first, cell.second, CellState::OBSTACLE);
                    else if (st.brush == BRUSH_ERASE)
                        st.map.set(cell.first, cell.second, CellState::FREE);
                    else if (st.brush == BRUSH_START) {
                        placeMarker(st.map, cell, CellState::START);
                        st.status = "起点已设: (" + std::to_string(cell.first) + "," +
                                    std::to_string(cell.second) + ")";
                    } else if (st.brush == BRUSH_GOAL) {
                        placeMarker(st.map, cell, CellState::GOAL);
                        st.status = "终点已设: (" + std::to_string(cell.first) + "," +
                                    std::to_string(cell.second) + ")";
                    } else if (st.brush == BRUSH_CUSTOM) {
                        st.map.set(cell.first, cell.second, CellState::CUSTOM);
                        st.status = "已标注自定义格子: (" + std::to_string(cell.first) + "," +
                                    std::to_string(cell.second) + ")";
                    }
                } else if (st.mode == MODE_PATH) {
                    // 自定义路径规划的终点: 点非障碍格
                    if (st.map.at(cell.first, cell.second) != CellState::OBSTACLE) {
                        st.flag = cell;
                        st.selected = cell;
                        st.path.clear();
                        st.hasPath = false;
                        st.pathIdx = 0;
                        st.status = "终点已设为(" + std::to_string(cell.first) + "," +
                                    std::to_string(cell.second) + ")，点“计算最短路径”";
                    } else {
                        st.status = "该格为障碍，不能设为终点";
                    }
                } else if (st.mode == MODE_AUTO) {
                    // 自动探索的自定义终点: 点非障碍格设为旗帜，点“开始探索”即从起点循迹到终点
                    if (st.map.at(cell.first, cell.second) != CellState::OBSTACLE) {
                        st.flag = cell;
                        st.selected = cell;
                        st.path.clear();
                        st.hasPath = false;
                        st.pathIdx = 0;
                        st.status = "终点已设为(" + std::to_string(cell.first) + "," +
                                    std::to_string(cell.second) + ")，点“开始探索”自动循迹";
                    } else {
                        st.status = "该格为障碍，不能设为终点";
                    }
                } else if (st.mode == MODE_CREATE) {
                    st.selected = cell;
                    st.status = "坐标(" + std::to_string(cell.first) + "," +
                                std::to_string(cell.second) + ") = " +
                                Map::stateName(st.map.at(cell.first, cell.second));
                } else {
                    st.selected = cell;   // MANUAL 等模式仅记录选中格
                }
            }
        }

        // ---- 键盘(手动探索移动) ----
        int lo = key & 0xFF;
        if (st.mode == MODE_MANUAL && (lo == 'w' || lo == 'W' || lo == 's' || lo == 'S' ||
                                       lo == 'a' || lo == 'A' || lo == 'd' || lo == 'D')) {
            int dr = 0, dc = 0;
            if (lo == 'w' || lo == 'W') dr = -1;
            else if (lo == 's' || lo == 'S') dr = 1;
            else if (lo == 'a' || lo == 'A') dc = -1;
            else if (lo == 'd' || lo == 'D') dc = 1;
            int nr = st.robot.first + dr, nc = st.robot.second + dc;
            if (nr >= 0 && nc >= 0 && nr < st.map.rows() && nc < st.map.cols()
                && st.map.at(nr, nc) != CellState::OBSTACLE) {
                st.robot = {nr, nc};
                int half = st.vision > 1 ? st.vision : 1;
                for (int rr = -half; rr <= half; ++rr)
                    for (int cc = -half; cc <= half; ++cc) {
                        int ar = nr + rr, ac = nc + cc;
                        if (ar >= 0 && ac >= 0 && ar < st.map.rows() && ac < st.map.cols())
                            st.view.set(ar, ac, st.map.at(ar, ac));
                    }
                st.view.set(nr, nc, st.map.at(nr, nc));
            }
        }

        // ---- 路径/自动探索动画逐步推进 ----
        if (st.hasPath && !st.path.empty() &&
            (st.mode == MODE_PATH || st.mode == MODE_AUTO)) {
            if (st.pathIdx < st.path.size()) {
                st.robot = st.path[st.pathIdx];
                ++st.pathIdx;
            } else {
                st.hasPath = false;
                st.status = (st.mode == MODE_PATH)
                                ? "路径演示完成，起点到终点共 " + std::to_string((int)st.path.size()) + " 步"
                                : "自动探索完成，已到达终点";
            }
        }

        if (key == 27) { running = false; }
    }//?	因为主循环每帧调用一次，而 waitKey(20) 又等了 20ms，所以这一小段每次只推进一步

    cv::destroyWindow(WIN);
}

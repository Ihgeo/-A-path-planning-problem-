//包含功能：地图创建，编辑
//格子状态定义，编辑与Cell，字符、文字三种形式转换
//读写.map文件

#ifndef MAP_H
#define MAP_H   //头文件保护

#include <string>
#include <vector>
#include <random>
#include <iostream>

// =====================================================================
// 地图数据结构
// =====================================================================
enum class CellState {
    FREE     = 0,   // 无障碍：白色
    OBSTACLE = 1,   // 有障碍：黑色
    UNKNOWN  = 2,   // 未知：灰色（用于探索任务）
    START    = 3,   // 自定义起点（青色）
    GOAL     = 4,   // 自定义终点/旗帜（绿色）
    CUSTOM   = 5    // 自定义其他格子（紫色）
};

// 格子在屏幕上绘制时对应的像素尺寸
const int CELL_PIXEL = 12;

class Map {
public:
    Map(int rows = 64, int cols = 64);   //构造函数，默认64*64大小
    Map(const Map& other) = default;     

    // ---- 基本访问 ----
    int rows() const { return rows_; }          //查询行数
    int cols() const { return cols_; }          //查询列数
    CellState at(int r, int c) const;           // 越界时返回 UNKNOWN，未越界返回（r,c）状态
    void set(int r, int c, CellState s);        //将（r,c）设置相应状态
    bool inBounds(int r, int c) const;          //判断（r,c）是否越界，越界为0，未越界为1

    // ---- 地图创建（1、2：随机初始化） ----
    void generateRandom(double obstacleRate, unsigned seed = 2026);      // 障碍比例，随机种子

    // ---- 坐标查询（4：点击画布查询该格状态） ----       
    static std::string stateName(CellState s);   //返回格子状态的文字表示

    // ---- 文件存储与读取（5：自定义方式存储并在文件读取） ----
    // 自定义文本格式：
    //   第1行：rows cols
    //   之后：每行 cols 个字符，0=无障碍 1=有障碍 2=未知
    bool saveToFile(const std::string& path) const;      //保存文件，文件头为行数 列数，格子状态用字符表示
    bool loadFromFile(const std::string& path);     
    static char stateToChar(CellState s);      //将每个格子的状态用字符表示：.#?SGX共六种
    static CellState charToState(char ch);     //字符/序号转状态

private:
    int rows_;     //数据成员-行数
    int cols_;     //数据成员-列数
    std::vector<std::vector<CellState>> grid_;    //创建二维动态数组，存储每个格子的状态
};

#endif // MAP_H

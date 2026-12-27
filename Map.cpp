#include "Map.h"
#include <fstream>
#include <sstream>
#include <cstdlib>
#include <filesystem>

// 构造函数：默认 64x64，全部初始化为”无障碍”
Map::Map(int rows, int cols)
    : rows_(rows), cols_(cols) {
    grid_.assign(rows_, std::vector<CellState>(cols_, CellState::FREE));  //通过vector的成员函数重置地图
}

bool Map::inBounds(int r, int c) const {
    return r >= 0 && r < rows_ && c >= 0 && c < cols_;
}

CellState Map::at(int r, int c) const {
    if (!inBounds(r, c))
        return CellState::UNKNOWN;
    return grid_[r][c];
}

void Map::set(int r, int c, CellState s) {
    if (inBounds(r, c))
        grid_[r][c] = s;
}

// ---------------------------------------------------------------------
// 2：随机初始化地图
// ---------------------------------------------------------------------
void Map::generateRandom(double obstacleRate, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            grid_[r][c] = (dist(rng) < obstacleRate)
                              ? CellState::OBSTACLE
                              : CellState::FREE;
        }
    }
}

// ---------------------------------------------------------------------
// 3：以文本方式在控制台显示每个格子状态
// ---------------------------------------------------------------------
char Map::stateToChar(CellState s) {
    switch (s) {
        case CellState::FREE:     return '.';
        case CellState::OBSTACLE: return '#';
        case CellState::UNKNOWN:  return '?';
        case CellState::START:    return 'S';
        case CellState::GOAL:     return 'G';
        case CellState::CUSTOM:   return 'X';
    }
    return '?';
}

std::string Map::stateName(CellState s) {
    switch (s) {
        case CellState::FREE:     return "无障碍(FREE)";
        case CellState::OBSTACLE: return "有障碍(OBSTACLE)";
        case CellState::UNKNOWN:  return "未知(UNKNOWN)";
        case CellState::START:    return "起点(START)";
        case CellState::GOAL:     return "终点/旗帜(GOAL)";
        case CellState::CUSTOM:   return "自定义(CUSTOM)";
    }
    return "未知";
}

// ---------------------------------------------------------------------
// 5：自定义方式在文件中存储地图，并可读取
// ---------------------------------------------------------------------
bool Map::saveToFile(const std::string& path) const {
    std::error_code ec;     //若错误，返回报告
    std::filesystem::path p(path);   
        std::filesystem::create_directories(p.parent_path(), ec);  //不存在就创建data文件夹

    std::ofstream ofs(path);
    if (!ofs) {
        std::cerr << "无法打开文件写入: " << path << "\n";
        return false;
    }
    ofs << rows_ << " " << cols_ << "\n";
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c)
            ofs << stateToChar(grid_[r][c]);
        ofs << "\n";
    }
    ofs.close();
    return true;
}

bool Map::loadFromFile(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) {
        std::cerr << "无法打开文件读取: " << path << "\n";
        return false;
    }
    int rows, cols;
    ifs >> rows >> cols;
    if (rows <= 0 || cols <= 0) {
        std::cerr << "地图文件头部非法\n";
        return false;
    }
    rows_ = rows;
    cols_ = cols;
    grid_.assign(rows_, std::vector<CellState>(cols_, CellState::FREE));

    std::string line;
    std::getline(ifs, line);  // 跳过头部行剩余的换行
    for (int r = 0; r < rows_; ++r) {
        if (!std::getline(ifs, line))
            break;
        for (int c = 0; c < cols_ && c < (int)line.size(); ++c) {
            grid_[r][c] = charToState(line[c]);
        }
    }
    ifs.close();
    return true;
}

CellState Map::charToState(char ch) {
    switch (ch) {
        case '0':
        case '.':
            return CellState::FREE;
        case '1':
        case '#':
            return CellState::OBSTACLE;
        case '2':
        case '?':
            return CellState::UNKNOWN;
        case '3':
        case 'S':
            return CellState::START;
        case '4':
        case 'G':
            return CellState::GOAL;
        case '5':
        case 'X':
            return CellState::CUSTOM;
    }
    return CellState::FREE;
}

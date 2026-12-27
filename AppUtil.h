//功能：两个辅助函数
//1.defaultMapPath()  取map文件的默认地址
//2.loadMapOrWarn(Map& m, const std::string& file)  判断是否成功载入地图
//3.chooseStartFlag(const Map& m, Pos& start, Pos& flag)  自动选择可到达的格子为终点，确保终点可到达

#ifndef APP_UTIL_H
#define APP_UTIL_H

// 用 inline 置于头文件，避免为这两个小函数单独建 .cpp。
#include "Map.h"
#include "Explore.h"
#include <string>
#include <queue>
#include <vector>
#include <cstdlib>

#ifdef _WIN32
#include <windows.h>
#endif


inline std::string defaultMapPath() {
#ifdef _WIN32
    char buf[MAX_PATH];
    DWORD n = GetModuleFileNameA(NULL, buf, MAX_PATH);  //  取 exe 所在目录，保证任何工作目录下都有效。
    std::string exe(buf, n);
    size_t pos = exe.find_last_of("\\/");
    std::string dir = (pos == std::string::npos)
                          ? std::string(".")
                          : exe.substr(0, pos);
    return dir + "\\data\\random_map.map";   //在它的基础上增加相对目录
#else
    return "data/random_map.map";
#endif
}

inline bool loadMapOrWarn(Map& m, const std::string& file) {
    if (m.loadFromFile(file))
        return true;
    std::cout << "未找到地图文件 " << file
              << "，请先用【地图创建程序】生成并保存。\n";   // 从文件读取地图：成功返回 true，否则输出提示并false
    return false;
}

// 选择地图上一对“在同一连通区域内”的无障碍格：起点与旗帜，
// 确保自动探索 / 路径规划演示能够可靠完成。
inline void chooseStartFlag(const Map& m, Pos& start, Pos& flag) {
    start = {-1, -1};
    for (int r = 0; r < m.rows() && start.first < 0; ++r)
        for (int c = 0; c < m.cols(); ++c) {
            if (m.at(r, c) == CellState::FREE) { start = {r, c}; break; }
        }
    if (start.first < 0) { flag = {-1, -1}; return; }       // 找第一个无障碍格作为起点

    int R = m.rows(), C = m.cols();         // BFS 求出与起点连通的整个无障碍区域
    std::vector<std::vector<bool>> vis(R, std::vector<bool>(C, false));
    std::vector<Pos> comp;
    std::queue<Pos> q;
    vis[start.first][start.second] = true;
    q.push(start);
    int dr[] = {-1, 1, 0, 0}, dc[] = {0, 0, -1, 1};
    while (!q.empty()) {
        Pos cur = q.front(); q.pop();
        comp.push_back(cur);
        for (int k = 0; k < 4; ++k) {
            int nr = cur.first + dr[k], nc = cur.second + dc[k];
            if (m.inBounds(nr, nc) && !vis[nr][nc] &&
                m.at(nr, nc) == CellState::FREE) {
                vis[nr][nc] = true;
                q.push({nr, nc});
            }
        }
    }

    // 旗帜取连通区域中距离起点最远的格
    flag = start;
    int bestD = -1;
    for (auto p : comp) {
        int d = std::abs(p.first - start.first) +
                std::abs(p.second - start.second);
        if (d > bestD) { bestD = d; flag = p; }
    }
}

#endif // APP_UTIL_H

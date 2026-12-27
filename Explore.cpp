#include "Explore.h"
#include <queue>
#include <set>
#include <functional>
#include <algorithm>
#include <cmath>

// 自动地图探索：向目标移动 + 盲区扩展
// =====================================================================
static std::vector<Pos> bfsOnKnown(const Map& view, Pos start, Pos goal) {
    int R = view.rows(), C = view.cols();
    std::vector<std::vector<int>> dist(R, std::vector<int>(C, -1));          //距离表
    std::vector<std::vector<Pos>> prev(R, std::vector<Pos>(C, {-1, -1}));    //前驱表
    std::queue<Pos> q;              //队列
    dist[start.first][start.second] = 0;
    q.push(start);
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};
    while (!q.empty()) {
        Pos cur = q.front(); q.pop();
        if (cur == goal)
            break;
        for (int k = 0; k < 4; ++k) {
            int nr = cur.first + dr[k], nc = cur.second + dc[k];
            if (!view.inBounds(nr, nc))
                continue;
            if (dist[nr][nc] != -1)
                continue;
            if (view.at(nr, nc) == CellState::OBSTACLE)   // 只走已知可通行格
                continue;
            dist[nr][nc] = dist[cur.first][cur.second] + 1;
            prev[nr][nc] = cur;
            q.push({nr, nc});
        }
    }
    if (dist[goal.first][goal.second] == -1)
        return {};
    // 回溯路径（不含起点）
    std::vector<Pos> path;
    Pos cur = goal;
    while (!(cur == start)) {
        path.push_back(cur);
        cur = prev[cur.first][cur.second];
    }
    std::reverse(path.begin(), path.end());
    return path;
}

// 找当前位置所在的“已知可通行区域”边界，返回一条到边界（尽头）的路径。
// 过程：从 start 出发，仅在“已知无障碍”格上 BFS，
//       到达任何一个其邻接格为 UNKNOWN 的已知无障碍格即停。
// 返回路径（不含起点）。若已知区域内找不到任何边界点，返回空。
static std::vector<Pos> bfsToFrontier(const Map& view, Pos start) {
    int R = view.rows(), C = view.cols();
    std::vector<std::vector<int>> dist(R, std::vector<int>(C, -1));  //创建距离表
    std::vector<std::vector<Pos>> prev(R, std::vector<Pos>(C, {-1, -1}));  //创建前驱表
    std::queue<Pos> q;        //队列q
    dist[start.first][start.second] = 0;  //在距离表中定义起点
    q.push(start);
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};

    Pos goal = {-1, -1};
    while (!q.empty()) {
        Pos cur = q.front(); q.pop();
        // 检查当前格是否是边界（有未知邻格）
        for (int k = 0; k < 4; ++k) {
            int nr = cur.first + dr[k], nc = cur.second + dc[k];
            if (view.inBounds(nr, nc) && view.at(nr, nc) == CellState::UNKNOWN) {
                goal = cur;
                break;
            }
        }
        if (goal.first >= 0)
            break;
        for (int k = 0; k < 4; ++k) {
            int nr = cur.first + dr[k], nc = cur.second + dc[k];
            if (!view.inBounds(nr, nc)) continue;
            if (dist[nr][nc] != -1) continue;
            if (view.at(nr, nc) == CellState::FREE) {   // 只在已知无障碍格上扩展
                dist[nr][nc] = dist[cur.first][cur.second] + 1;
                prev[nr][nc] = cur;
                q.push({nr, nc});
            }
        }
    }
    if (goal.first < 0)
        return {};
    std::vector<Pos> path;
    Pos cur = goal;
    while (!(cur == start)) {
        path.push_back(cur);
        cur = prev[cur.first][cur.second];
    }
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<Pos> planAutoExplore(const Map& realMap, Map& view,
                                 Pos start, Pos flag, int vision) {
    Pos pos = start;
    int steps = 0;
    const int MAX_STEPS = 300000;   // 防止死循环的保护上限
    std::vector<Pos> fullPath;

    auto revealAt = [&](Pos p) {
        int half = std::max(1, vision);
        for (int dr = -half; dr <= half; ++dr)
            for (int dc = -half; dc <= half; ++dc) {
                int nr = p.first + dr, nc = p.second + dc;
                if (realMap.inBounds(nr, nc))
                    view.set(nr, nc, realMap.at(nr, nc));
            }
    };

    const int dr[] = {-1, 1, 0, 0};
    const int dc[] = {0, 0, -1, 1};

    // 只允许走到“真实地图里非障碍”的相邻格：未知格先探测，
    // 是障碍就登记为障碍、绝不踏上去；旗帜(GOAL)、起点(START)、自定义格(CUSTOM)
    // 都是可通行可占领的格子，因此机器人最终能“占领旗帜所在格”。
    auto tryStep = [&](Pos p) -> bool {
        if (!realMap.inBounds(p.first, p.second)) return false;
        if (realMap.at(p.first, p.second) == CellState::OBSTACLE) {
            revealAt(p);            // 探出是障碍 → 只在 view 上登记，不移动
            return false;
        }
        pos = p;
        revealAt(pos);
        fullPath.push_back(pos);
        return true;
    };

    revealAt(pos);

    while (pos != flag && steps < MAX_STEPS) {
        ++steps;
        revealAt(pos);   // 边走边刷新视野：脚下与四周的最新真实状态
        //    把“未知”格也当作可通行去试探，已知障碍被避开；碰撞障碍则登记后停下重新规划。
        std::vector<Pos> seg = planShortestPath(view, pos, flag);
        bool moved = false;
        Pos before = pos;
        for (Pos p : seg) {
            if (!tryStep(p)) break;      // 下一格是未知障碍 → 停下，下一轮重新规划
            moved = true;
            if (pos == flag) break;
        }

        if (pos == flag) break;

        //若首格是障碍,就向“已知可通行区域”的边界扩展，探开一格未知区后再继续。
        if (!moved) {
            std::vector<Pos> frontier = bfsToFrontier(view, pos);
            bool fmoved = false;
            for (Pos p : frontier) {
                if (!tryStep(p)) break;
                fmoved = true;
            }
            // 抵达边界后，就近“试探”一个相邻的未知格：非障碍就踏进去，扩大已知区
            for (int k = 0; k < 4; ++k) {
                Pos u = {pos.first + dr[k], pos.second + dc[k]};
                if (!realMap.inBounds(u.first, u.second)) continue;
                if (view.at(u.first, u.second) == CellState::UNKNOWN &&
                    realMap.at(u.first, u.second) != CellState::OBSTACLE) {
                    tryStep(u);      // 只是把未知区探开一格
                    break;
                }
            }
            if (!fmoved && pos == before) {  // 已知可通行区域已全部探明且无法再扩大，仍未到旗帜 → 视为无法到达
                break;
            }
        }
    }

    if (pos != flag)
        fullPath.clear();   // 未到达旗帜，视为失败（返回空由上层提示）
    return fullPath;
}

// =====================================================================
// A* 全局最短路径（地图全开）
// =====================================================================
std::vector<Pos> planShortestPath(const Map& map, Pos start, Pos goal) {
    int R = map.rows(), C = map.cols();

    // 优先队列中存 (f, g, r, c)
    using Node = std::tuple<int, int, int, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    std::vector<std::vector<int>> g(R, std::vector<int>(C, -1));
    std::vector<std::vector<Pos>> prev(R, std::vector<Pos>(C, {-1, -1}));

    auto heur = [&](int r, int c) {
        return std::abs(r - goal.first) + std::abs(c - goal.second);
    };

    g[start.first][start.second] = 0;
    pq.push({heur(start.first, start.second), 0, start.first, start.second});

    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};

    while (!pq.empty()) {
        auto [f, curG, r, c] = pq.top();
        pq.pop();
        if (curG > g[r][c])
            continue;   // 过期节点
        if (r == goal.first && c == goal.second)
            break;
        for (int k = 0; k < 4; ++k) {
            int nr = r + dr[k], nc = c + dc[k];
            if (!map.inBounds(nr, nc)) continue;
            if (map.at(nr, nc) == CellState::OBSTACLE) continue;
            int ng = curG + 1;
            if (g[nr][nc] == -1 || ng < g[nr][nc]) {
                g[nr][nc] = ng;
                prev[nr][nc] = {r, c};
                pq.push({ng + heur(nr, nc), ng, nr, nc});
            }
        }
    }

    if (g[goal.first][goal.second] == -1)
        return {};

    std::vector<Pos> path;
    Pos curpos = goal;
    while (!(curpos == start)) {
        path.push_back(curpos);
        curpos = prev[curpos.first][curpos.second];
    }
    std::reverse(path.begin(), path.end());
    return path;
}


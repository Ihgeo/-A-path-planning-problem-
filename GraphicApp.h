#ifndef GRAPHIC_APP_H
#define GRAPHIC_APP_H

#include <string>

// =====================================================================
// 图形主程序（中间画布 + 四周按钮的统一图形界面）
// =====================================================================

// 进入图形主程序并一直运行，直到用户点“退出”。
// defaultMap 为默认地图文件路径。
void runGraphicApp(const std::string& defaultMap);

#endif // GRAPHIC_APP_H

#include <iostream>
#include <filesystem>

#ifdef _WIN32
// 禁止 <windows.h> 自动定义 min/max 宏，否则会导致 std::max/std::min
// 编译报错 C2589。
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "AppUtil.h"     
#include "GraphicApp.h"  

int main() {
#ifdef _WIN32
    SetConsoleOutputCP(65001);   // 防止中文乱码：把本程序的控制台输入/输出代码页设为 UTF-8(65001)。
    SetConsoleCP(65001);
#endif

    const std::string DEFAULT_MAP = defaultMapPath();      // 默认地图文件路径
    std::error_code ec;                                       
    std::filesystem::create_directories(
        std::filesystem::path(DEFAULT_MAP).parent_path(), ec);  //在默认位置创建data文件夹

    runGraphicApp(DEFAULT_MAP);            // 进入统一图形界面，直到用户选择退出

    return 0;
}

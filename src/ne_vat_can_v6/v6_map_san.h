#pragma once
// MAP SAN THAT 1/12/2026: thay doi luat, 2 trong 4 o co hop. CHI AP CHO V6, CHUA AP cho ban khac (include/map_config.h giu map cu).
// Don vi mm, he toa do sa ban. Tam hop; moi hop 100 x 100. V6 BO QUA VL53 nen map nay chi de ve / tinh vung cam cho brain, khong dung ne vat.
#include <stdint.h>

namespace V6Map {
constexpr int MAP_WIDTH = 1800, MAP_HEIGHT = 1200, BOX = 100;
struct Rect { int16_t xmin, ymin, xmax, ymax; };
constexpr Rect FORBIDDEN = {600, 0, 1200, 600};   // vung cam
struct Pt { int16_t x, y; };
constexpr Pt FIXED[] = {   // 17 hop LUC NAO CUNG CO: T1..T17
    {50, 150}, {550, 250}, {300, 350}, {550, 450}, {50, 550}, {50, 750}, {350, 900}, {450, 1150},
    {650, 750}, {750, 650}, {850, 1000}, {950, 650}, {1150, 1150}, {1250, 850}, {1450, 450}, {1450, 150}, {1750, 250}};
constexpr int FIXED_COUNT = int(sizeof(FIXED) / sizeof(FIXED[0]));
// 4 vi tri, moi luot chay co DUNG 2 vi tri co hop; cap hop le: 12, 13, 14, 23, 24 (khong bao gio 34)
constexpr Pt SLOTS[] = {{1450, 650}, {1550, 950}, {1550, 350}, {1350, 550}};
constexpr int SLOT_COUNT = int(sizeof(SLOTS) / sizeof(SLOTS[0]));
constexpr int START_X = 300, START_Y = -65, START_HEADING_DEG = 90;   // vach dich: y = 0, x 1200..1800
constexpr int FINISH_LEFT = 1200, FINISH_RIGHT = 1800, FINISH_LINE = 0;
}  // namespace V6Map

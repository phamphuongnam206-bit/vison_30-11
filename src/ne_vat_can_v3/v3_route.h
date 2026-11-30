#pragma once
#include <stdint.h>
// Lo trinh cho ne_vat_can (ROUTE_ENABLE = 1): diem (x, y) mm tren he toa do sa ban cua xe (START 300, -65,
// huong 90 do = len). Diem dau = START.
// Lay tu log nguoi dung day tay xe tu START ve dich (30/11/2026, firmware ne_vat_can trang thai READY:
// cot 4, 5 cua dong #RC; gyro chay, 2 encoder deu dem). 73 diem, dai ~2507 mm, dich (1319, 27).
// Xe chay lai bang chinh odometry cua no nen sai so ghi lai cung lap lai.
// Thay lo trinh: dan cac cap x,y moi (cot 4, 5 cua dong #RC, hoac cot 3, 4 cua #MAPPT tu do_map) vao day,
// giu dong START dau tien. (Lo trinh cu, log test_static_route 30/11: xem lich su git.)
static const int16_t ROUTE_POINTS[][2] = {   // int16: tiet kiem flash (V3). V3 30/11: diem day xa hop map / vung cam (khe than xe >= 30 mm, lech <= 38 mm so voi ban V2)
    // START
    {300, -65}, {300, -55}, {300, -32}, {297, -4}, {290, 23},
    {283, 49}, {276, 76}, {269, 102}, {256, 127}, {243, 152},
    {225, 179}, {207, 205}, {188, 229}, {171, 263}, {165, 288},
    {164, 323}, {163, 358}, {162, 393}, {166, 414}, {176, 448},
    {195, 476}, {220, 504}, {245, 533}, {269, 561}, {294, 590},
    {319, 618}, {343, 647}, {368, 675}, {393, 704}, {417, 732},
    {442, 761}, {467, 789}, {491, 818}, {516, 846}, {542, 864},
    {570, 880}, {613, 891}, {636, 892}, {659, 894}, {682, 895},
    {722, 883}, {763, 871}, {803, 860}, {844, 848}, {884, 836},
    {925, 824}, {965, 813}, {1006, 801}, {1046, 789}, {1069, 780},
    {1103, 753}, {1139, 733}, {1161, 724}, {1183, 714}, {1204, 704},
    {1226, 695}, {1248, 685}, {1265, 666}, {1277, 638}, {1288, 602},
    {1290, 554}, {1293, 507}, {1295, 459}, {1298, 412}, {1300, 364},
    {1303, 316}, {1305, 269}, {1308, 221}, {1310, 174}, {1313, 126},
    {1315, 79}, {1318, 31}, {1319, 27}, {1320, 5}, {1320, -10}
};
static const int ROUTE_POINT_COUNT = int(sizeof(ROUTE_POINTS) / sizeof(ROUTE_POINTS[0]));

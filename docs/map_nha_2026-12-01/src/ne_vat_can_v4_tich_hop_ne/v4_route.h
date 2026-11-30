#pragma once
#include <stdint.h>
// Lo trinh cho ne_vat_can V4 (ROUTE_ENABLE = 1): diem (x, y) mm tren he toa do sa ban cua xe (START 300, -65, huong 90 do = len). Diem dau = START.
// V4 (1/12/2026): lo trinh MOI do nguoi dung day tay lai (firmware do_map, 120 diem, dai 2553 mm, dich (1326, -77)); V4 CAT duoi ve y = -10 nhu V3: diem dich xa hon thi tuong / mep ban sau vach bi coi la vat la chan tuyen -> doi tuyen R2 sai (log 1/12),
// roi TOI UU khe than xe (hinh chu nhat CAR_* 70/50/55/55, hop + vung cam): day diem xa hop toi khe >= 30 mm, lech toi da 45 mm so voi duong day tay
// (ban day tay goc: khe T3 = T9 = 0 mm, vung cam 4 mm). Lo trinh cu (V3, 75 diem) giu o src/ne_vat_can_v3/v3_route.h.
// V4 (2/12): log chay that quet T12 (J11 thay T12 cach 58 mm o x 950..1000, xe thap hon tuyen ~20 mm): doan x 850..1160 NANG toi 22 mm
// (len dan 850 -> 990, giu toi 1030, ha dan toi 1160; dung doc dau cos, KHONG nang gap: nang 22 mm trong 60 mm lam hong test ne cuc bo).
// Thay lo trinh: dan cac cap x, y moi (#MAPPT cua do_map) vao day, roi chay lai cong cu toi uu (khe) va kiem tra tuyen du phong v4_detour.h.
static const int16_t ROUTE_POINTS[][2] = {   // int16: tiet kiem flash
    // START
    {300, -65}, {298, -44}, {296, -24}, {294, -3}, {292, 18},
    {283, 37}, {274, 55}, {265, 74}, {256, 92}, {247, 111},
    {238, 129}, {229, 148}, {220, 167}, {211, 185}, {201, 204},
    {192, 223}, {183, 241}, {174, 260}, {165, 278}, {156, 297},
    {158, 330}, {160, 362}, {162, 395}, {169, 425}, {176, 451},
    {190, 467}, {203, 483}, {217, 498}, {231, 514}, {244, 530},
    {258, 545}, {272, 561}, {285, 576}, {299, 592}, {313, 608},
    {327, 623}, {340, 639}, {354, 655}, {368, 670}, {382, 686},
    {395, 702}, {409, 717}, {423, 733}, {437, 748}, {451, 764},
    {465, 780}, {479, 795}, {492, 811}, {506, 827}, {520, 842},
    {534, 858}, {550, 871}, {569, 881}, {591, 888}, {618, 890},
    {644, 889}, {669, 889}, {695, 888}, {718, 882}, {743, 877},
    {763, 870}, {783, 864}, {803, 857}, {824, 850}, {844, 843},
    {864, 838}, {884, 833}, {905, 830}, {925, 829}, {945, 827},
    {965, 823}, {986, 819}, {1006, 812}, {1026, 805}, {1045, 795},
    {1064, 783}, {1084, 770}, {1103, 755}, {1122, 741}, {1141, 729},
    {1160, 718}, {1179, 709}, {1198, 700}, {1217, 691}, {1236, 679},
    {1254, 668}, {1268, 652}, {1279, 634}, {1287, 611}, {1288, 588},
    {1290, 565}, {1291, 542}, {1293, 519}, {1294, 496}, {1296, 473},
    {1297, 450}, {1298, 427}, {1300, 404}, {1301, 382}, {1302, 359},
    {1303, 336}, {1304, 313}, {1306, 290}, {1307, 268}, {1308, 245},
    {1309, 222}, {1310, 200}, {1311, 177}, {1312, 155}, {1313, 133},
    {1314, 110}, {1314, 87}, {1316, 67}, {1318, 46}, {1320, 24},
    {1322, 3}, {1323, -10}
};
static const int ROUTE_POINT_COUNT = int(sizeof(ROUTE_POINTS) / sizeof(ROUTE_POINTS[0]));

// UU TIEN PHIA NE theo hop T (T1..T17 theo thu tu): s = quang duong tren tuyen chinh toi diem gan hop nhat (mm); V = +1 ne TRAI / -1 ne PHAI = phia XA hop (de con quay lai tuyen).
// Tinh tu hinh hoc (tuyen + include/map_config.h): hop nam ben nao cua tuyen thi ne sang ben kia. T1 phai, T3 / T9 / T12 trai ... (dung nhu nguoi dung neu). Tinh lai khi doi tuyen.
static const int16_t SIDE_PREF_S[] = {306, 183, 456, 785, 550, 692, 997, 1134, 1216, 1389, 1371, 1583, 1604, 1789, 2105, 2405, 2318};
static const int8_t  SIDE_PREF_V[] = {-1, +1, +1, +1, -1, -1, -1, -1, +1, +1, -1, +1, -1, -1, -1, -1, -1};
static const int SIDE_PREF_N = int(sizeof(SIDE_PREF_S) / sizeof(SIDE_PREF_S[0]));

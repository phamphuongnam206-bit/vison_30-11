#pragma once
// Lo trinh cho ne_vat_can (ROUTE_ENABLE = 1): diem (x, y) mm tren he toa do sa ban cua xe (START 300, -65,
// huong 90 do = len). Diem dau = START.
// Lay tu log nguoi dung day tay xe tu START ve dich (30/11/2026, firmware ne_vat_can trang thai READY:
// cot 4, 5 cua dong #RC; gyro chay, 2 encoder deu dem). 73 diem, dai ~2507 mm, dich (1319, 27).
// Xe chay lai bang chinh odometry cua no nen sai so ghi lai cung lap lai.
// Thay lo trinh: dan cac cap x,y moi (cot 4, 5 cua dong #RC, hoac cot 3, 4 cua #MAPPT tu do_map) vao day,
// giu dong START dau tien. (Lo trinh cu, log test_static_route 30/11: xem lich su git.)
static const float ROUTE_POINTS[][2] = {
    {300.0f, -65.0f},   // START
    {300.0f, -55.0f}, {300.0f, -32.0f}, {297.0f, -4.0f}, {292.0f, 26.0f}, {286.0f, 55.0f},
    {278.0f, 78.0f}, {269.0f, 102.0f}, {257.0f, 126.0f}, {243.0f, 152.0f}, {227.0f, 181.0f},
    {211.0f, 209.0f}, {196.0f, 237.0f}, {185.0f, 275.0f}, {179.0f, 311.0f}, {177.0f, 332.0f},
    {177.0f, 353.0f}, {178.0f, 374.0f}, {182.0f, 406.0f}, {188.0f, 436.0f}, {199.0f, 471.0f},
    {212.0f, 498.0f}, {224.0f, 515.0f}, {247.0f, 544.0f}, {279.0f, 585.0f}, {309.0f, 623.0f},
    {334.0f, 653.0f}, {368.0f, 694.0f}, {393.0f, 723.0f}, {409.0f, 740.0f}, {434.0f, 761.0f},
    {463.0f, 789.0f}, {503.0f, 827.0f}, {522.0f, 840.0f}, {546.0f, 855.0f}, {578.0f, 872.0f},
    {617.0f, 887.0f}, {645.0f, 894.0f}, {658.0f, 895.0f}, {682.0f, 895.0f}, {729.0f, 890.0f},
    {766.0f, 881.0f}, {800.0f, 870.0f}, {834.0f, 857.0f}, {876.0f, 843.0f}, {922.0f, 829.0f},
    {961.0f, 816.0f}, {1008.0f, 801.0f}, {1046.0f, 789.0f}, {1069.0f, 780.0f}, {1111.0f, 761.0f},
    {1163.0f, 741.0f}, {1199.0f, 727.0f}, {1220.0f, 715.0f}, {1227.0f, 709.0f}, {1236.0f, 700.0f},
    {1248.0f, 685.0f}, {1261.0f, 662.0f}, {1269.0f, 639.0f}, {1282.0f, 596.0f}, {1289.0f, 565.0f},
    {1297.0f, 530.0f}, {1303.0f, 489.0f}, {1305.0f, 436.0f}, {1308.0f, 384.0f}, {1310.0f, 328.0f},
    {1311.0f, 269.0f}, {1311.0f, 211.0f}, {1313.0f, 158.0f}, {1314.0f, 99.0f}, {1316.0f, 52.0f},
    {1318.0f, 31.0f}, {1319.0f, 27.0f},   // dich
};
static const int ROUTE_POINT_COUNT = int(sizeof(ROUTE_POINTS) / sizeof(ROUTE_POINTS[0]));

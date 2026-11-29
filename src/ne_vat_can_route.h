#pragma once
// Lo trinh cho ne_vat_can (ROUTE_ENABLE = 1): diem (x, y) mm tren he toa do sa ban cua xe (START 300, -65,
// huong 90 do = len). Lay tu log nguoi dung day tay xe tu START ve dich (30/11/2026, firmware test_static_route
// gui vi tri luc WAIT_START). Diem dau = START; doan START -> diem log dau tien khong co trong log: noi thang.
// Xe chay lai bang chinh odometry cua no nen sai so ghi lai cung lap lai (toa do khong can khop hinh sa ban).
// Thay lo trinh: dan cac cap x,y moi (cot 2, 3 cua dong log) vao day, giu dong START dau tien.
static const float ROUTE_POINTS[][2] = {
    {300.0f, -65.0f},   // START
    {129.9f, 352.4f}, {112.6f, 358.5f}, {97.0f, 359.0f}, {56.8f, 351.2f}, {4.4f, 350.6f},
    {-58.4f, 355.4f}, {-121.0f, 360.3f}, {-174.2f, 365.0f}, {-232.6f, 370.7f}, {-302.4f, 374.1f},
    {-375.2f, 374.8f}, {-433.3f, 380.1f}, {-462.2f, 388.0f}, {-468.9f, 391.8f}, {-493.5f, 410.3f},
    {-518.2f, 438.7f}, {-549.7f, 475.2f}, {-590.0f, 521.3f}, {-623.0f, 560.6f}, {-663.5f, 606.7f},
    {-709.5f, 659.9f}, {-745.3f, 701.1f}, {-792.2f, 761.3f}, {-837.4f, 817.7f}, {-875.4f, 872.3f},
    {-901.1f, 926.9f}, {-912.8f, 975.7f}, {-911.1f, 1032.1f}, {-905.9f, 1092.6f}, {-898.0f, 1180.6f},
    {-888.1f, 1263.8f}, {-907.1f, 1298.7f},   // dich
};
static const int ROUTE_POINT_COUNT = int(sizeof(ROUTE_POINTS) / sizeof(ROUTE_POINTS[0]));

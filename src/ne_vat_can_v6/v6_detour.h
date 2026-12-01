#pragma once
// Tuyen du phong cua V3 (toa do SA BAN, mm; dinh dau tien nam TREN tuyen chinh 73 diem = diem re nhanh). Vat la chan hanh lang trai
// (x ~ 1300, rong ~ 200 mm giua vung cam va hop 15 / 16) -> xe re nhanh sang hanh lang phai (x ~ 1600, giua hop 15 / 16 va 17)
// roi qua vach (dich: x 1200..1800, y = 0). Khe than xe (CAR_*) doc tuyen da lam muon: >= 27 mm voi hop map / vung cam (do bang
// chuong trinh thiet ke 30/11); xem bo test test/ne_vat_can_v4_detour.cpp.
#include "v6_core.h"
#include "v6_route.h"

namespace Ne {
static const int16_t DT_R3[][2] = {   // vong tren T14: re nhanh som (x 1008), len y ~ 1000, sang phai, xuong x = 1600
    {1008, 801}, {1030, 880}, {1035, 960}, {1060, 1000}, {1140, 1000}, {1250, 1000}, {1360, 1000}, {1500, 950},
    {1590, 860}, {1600, 760}, {1600, 600}, {1600, 450}, {1600, 300}, {1600, 150}, {1600, -10}};
static const int16_t DT_R1[][2] = {   // sang phai o y ~ 650-700 (tren T15), xuong x = 1600
    {1111, 761}, {1200, 700}, {1300, 665}, {1450, 630}, {1540, 595}, {1590, 540}, {1600, 450}, {1600, 300}, {1600, 150}, {1600, -10}};
static const int16_t DT_R2[][2] = {   // xuong hanh lang trai den y ~ 400, sang phai qua khe giua T15 va T16 (y ~ 300), xuong x = 1600
    {1305, 436}, {1308, 390}, {1330, 335}, {1380, 302}, {1460, 298}, {1545, 285}, {1590, 250}, {1600, 190}, {1600, 100}, {1600, -10}};
static const int16_t DT_R4[][2] = {   // thoat muon: ngay truoc cua hanh lang trai (x 1248, y 685) sang phai o y ~ 600 (tren T15), xuong x = 1600
    {1248, 685}, {1290, 650}, {1350, 618}, {1420, 600}, {1490, 596}, {1560, 580}, {1596, 530}, {1600, 450}, {1600, 300}, {1600, 150}, {1600, -10}};
#define NVC3_N(a) uint8_t(sizeof(a) / sizeof((a)[0]))
static const DetourPath DETOURS[] = {{"R3", DT_R3, NVC3_N(DT_R3)}, {"R1", DT_R1, NVC3_N(DT_R1)}, {"R4", DT_R4, NVC3_N(DT_R4)}, {"R2", DT_R2, NVC3_N(DT_R2)}};
constexpr int DETOUR_COUNT = int(sizeof(DETOURS) / sizeof(DETOURS[0]));

// Dung tuyen chinh + vung canh giac + tuyen du phong (dung chung firmware / test host). Goi truoc MOI lan chay (tuyen bi doi tuyen
// giua chung phai dung lai).
inline bool armMainRoute(Route &r, Brain &b, float sx, float sy, float sh) {
    const V6RouteDef &rd = V6_ROUTES[v6RouteSel() < V6_ROUTE_COUNT ? v6RouteSel() : 0];   // V6: lo trinh dang chon
    if (!r.build(rd.pts, rd.n, sx, sy, sh)) return false;
    P.goalAt = r.length() - 10 + GOAL_EXTRA_MM;
#if V6_REPLAY
    b.vigS = 1e9f;   // V6: khong vung canh giac, khong tuyen du phong, khong uu tien phia ne (khong co so do ToF)
    return true;
#endif
    b.vigS = r.sAtMapX(VIG_FROM_X_MM, sx);
    b.setDetours(DETOURS, DETOUR_COUNT, sx, sy, sh);
    b.setSidePref(SIDE_PREF_S, SIDE_PREF_V, SIDE_PREF_N);
    return true;
}
}  // namespace Ne

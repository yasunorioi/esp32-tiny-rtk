/* rtk_obs.c : 観測のマッチング・参照衛星選択 */
#include "rtk_types.h"
#include "rtk_sat.h"
#include "rtk_obs.h"

int obs_index(const obs_t *o, int sat) {
    for (int i = 0; i < o->n; i++)
        if (o->data[i].sat == sat) return i;
    return -1;
}

int sys_index(int sys) {
    switch (sys) {
        case SYS_GPS: return 0;
        case SYS_GAL: return 1;
        case SYS_QZS: return 2;
        case SYS_BDS: return 3;
        default:      return -1;
    }
}

int select_refsat(const int *sats, const int *sys, const double *el, int n,
                  int refsat[4]) {
    double bestel[4] = { -1e9, -1e9, -1e9, -1e9 };
    for (int k = 0; k < 4; k++) refsat[k] = 0;
    for (int i = 0; i < n; i++) {
        int si = sys_index(sys[i]);
        if (si < 0) continue;
        if (el[i] > bestel[si]) { bestel[si] = el[i]; refsat[si] = sats[i]; }
    }
    int cnt = 0;
    for (int k = 0; k < 4; k++) if (refsat[k]) cnt++;
    return cnt;
}

/* base_coast.c : 基準局観測の時刻外挿。base_coast.h 参照。 */
#include <string.h>
#include "base_coast.h"
#include "rtk_sat.h"      /* gtime_diff */

void base_extrap(const obs_t *b0, const obs_t *b1, gtime_t target, double maxage, obs_t *out) {
    out->time = target; out->n = 0;
    double age = gtime_diff(target, b0->time);
    if (age < -0.6 || age > maxage) return;               /* b0が未来 or 古すぎ */
    for (int i = 0; i < b0->n; i++) {
        const obsd_t *d0 = &b0->data[i];
        const obsd_t *d1 = 0;
        for (int j = 0; j < b1->n; j++) if (b1->data[j].sat == d0->sat) { d1 = &b1->data[j]; break; }
        double dtb = d1 ? gtime_diff(b0->time, b1->time) : 0.0;
        int rate_ok = d1 && dtb > 0.1 && dtb < 3.0;       /* finite-diff の基線 */
        if (out->n >= MAXOBS) break;
        obsd_t *o = &out->data[out->n];
        memset(o, 0, sizeof(*o)); o->sat = d0->sat; o->time = target;
        int any = 0;
        for (int f = 0; f < NFREQ; f++) {
            if (d0->P[f] != 0.0 && rate_ok && d1->P[f] != 0.0) {
                o->P[f] = d0->P[f] + (d0->P[f] - d1->P[f]) / dtb * age; any = 1;
            }
            if (d0->L[f] != 0.0 && rate_ok && d1->L[f] != 0.0 &&
                !(d0->LLI[f] & 1) && !(d1->LLI[f] & 1)) {
                o->L[f] = d0->L[f] + (d0->L[f] - d1->L[f]) / dtb * age;
                o->LLI[f] = d0->LLI[f];
            }
        }
        if (any) out->n++;
    }
}

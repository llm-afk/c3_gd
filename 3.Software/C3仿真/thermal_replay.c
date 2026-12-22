// Host-only replay. Input contains no reference temperatures.
#include <stdio.h>
#include <math.h>
#include "axis_thermal.h"

int main(void)
{
    axis_thermal_prediction_t s = {0};
    float dt, i2, motor, measurement;
    int ok;
    while ((ok = scanf("%f %f %f %f", &dt, &i2, &motor, &measurement)) == 4) {
        if (!(dt > 0 && dt <= .2f)) return 2;
        unsigned n = (unsigned)(dt*1000 + .5f);
        if (!n) n = 1;
        for (unsigned j=0; j<n; ++j) {
            axis_thermal_predict(&s,&axis_thermal_weights,dt/n,i2,motor,j+1==n ? measurement : NAN);
            if (!s.valid) return 3;
        }
        printf("%.8g\n",s.celsius);
    }
    return ok == EOF ? 0 : 1;
}

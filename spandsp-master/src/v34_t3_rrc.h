/* V.34 §9 T/3 receive pulse, shared by the receiver and ROM table builder. */
#ifndef V34_T3_RRC_H
#define V34_T3_RRC_H
#include <math.h>

static inline void v34_t3_rrc_coefficients(float *coeff, int taps)
{
    const double beta = 0.12;       /* V.34 §9: 12% excess bandwidth. */
    const int centre = taps/2;
    double power = 0.0;
    int i;

    for (i = 0;  i < taps;  i++)
    {
        double t = (i - centre)/3.0;
        double h;

        if (fabs(t) < 1e-10)
            h = 1.0 - beta + 4.0*beta/M_PI;
        else if (fabs(fabs(4.0*beta*t) - 1.0) < 1e-8)
            h = beta/sqrt(2.0)*((1.0 + 2.0/M_PI)*sin(M_PI/(4.0*beta))
                              + (1.0 - 2.0/M_PI)*cos(M_PI/(4.0*beta)));
        else
            h = (sin(M_PI*t*(1.0 - beta))
                 + 4.0*beta*t*cos(M_PI*t*(1.0 + beta)))
              / (M_PI*t*(1.0 - 16.0*beta*beta*t*t));
        coeff[i] = (float)h;
        power += h*h;
    }
    power = sqrt(power);
    for (i = 0;  i < taps;  i++)
        coeff[i] /= (float)power;
}
#endif

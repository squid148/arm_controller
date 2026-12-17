///ik.c
#include <math.h>
#include "ik.h"

int ik_solve(const ArmGeometry *g, float x, float y, float z,
             float pitch, JointAngles *out)
{
    //step 1: base angle, theta 0, and horizontal distance r
    float r=sqrtf((x*x)+(y*y));
    float Theta_0=atan2f(y,x);
    //step 2: wrist point rw, zw
    float rw=r - (g->L1) * cos(pitch);                     //remember -> is the same as (*g).L1 pointer to the g ArmGeo struct
    float zw=z - (g->H) - ((g->L3) * sinf(pitch));

    //step 3: D; if outside [-1, 1] return IK_OUT_OF_REACH; elbow = -acosf(D)
    float D=((rw*rw) + (zw * zw) - (g->L1 * g->L1) - (g->L2 * g->L2 ))/(2*(g->L1)*(g->L2));
    if (-1.0f > D || D > 1.0f) {
        return IK_OUT_OF_REACH;
    }   
    float Theta_2=-acosf(D);

    //step 4: shoulder
    float Theta_1; 
    // TODO step 5: wrist 
    // TODO write all four into *out, return IK_OK 
}

void fk_solve(const ArmGeometry *g, const JointAngles *q,
              float *x, float *y, float *z)
{
    /* TODO: absolute angles a1 = shoulder, a2 = a1 + elbow, a3 = a2 + wrist,
       then r and z from the FK equations, then x and y from r and base */
}
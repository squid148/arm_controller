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
    float rw=r - (g->L3) * cosf(pitch);                     //remember -> is the same as (*g).L3 pointer to the g ArmGeo struct
    float zw=z - (g->H) - ((g->L3) * sinf(pitch));

    //step 3: D; if outside [-1, 1] return IK_OUT_OF_REACH; elbow = -acosf(D)
    float D=((rw*rw) + (zw * zw) - (g->L1 * g->L1) - (g->L2 * g->L2 ))/(2.0f*(g->L1)*(g->L2));
    if (-1.0f > D || D > 1.0f) {
        return IK_OUT_OF_REACH;
    }   
    float Theta_2=-acosf(D);

    //step 4: shoulder
    float alpha = atan2f(zw,rw);
    float beta = atan2f(g->L2 * sinf(Theta_2), (g->L1) + ((g->L2) *cosf(Theta_2)));
    float Theta_1 = alpha - beta; 
    //step 5: wrist
    float Theta_3=pitch-Theta_1-Theta_2; 
    // write all 4 into *out q and return IK_OK 
    out->base =Theta_0;
    out->shoulder=Theta_1;
    out->elbow=Theta_2;
    out->wrist=Theta_3;
    return IK_OK;
}

void fk_solve(const ArmGeometry *g, const JointAngles *q,
              float *x, float *y, float *z)
{
    //FK equations using IK data stored in addresses in q of out struct
       float r1 = (g->L1*cosf(q->shoulder));
       float r2 = (g->L2*cosf(q->shoulder + q->elbow));
       float r3 = (g ->L3*cosf(q->shoulder + q->elbow + q->wrist));

       float z1 = (g->L1*sinf(q->shoulder));
       float z2 = (g->L2*sinf(q->shoulder + q->elbow));
       float z3 = (g ->L3*sinf(q->shoulder + q->elbow + q->wrist));
       //side on view output target
       float rt = r1+r2+r3;
        *z = g->H + z1+z2+z3;

        // base top down cartesian x,y target
        *x= rt*cosf(q->base);
        *y= rt*sinf(q->base);
}
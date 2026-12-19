/* test/test_ik.c   build: gcc -std=c99 -Wall -I.. test_ik.c ../ik.c -lm */
#include <stdio.h>
#include <math.h>
#include "ik.h"

#define DEG2RAD (3.14159265f / 180.0f)

void reach_sweep (const ArmGeometry *g, float z) {
    JointAngles q; //new joing angles struct
    int r_min=-1; //-1 means not found yet
    int r_max=-1; //

    for (int r=100; r<=600; r++) {//100 to 600 sweep in incremements of 1
        int s=ik_solve(g,r,0.0f,z,0.0f, &q);
            if (s==0){
                if (r_min <0){ //inner edge assignment
                    r_min=r;
                }
                r_max = r; // no need for condition loop since r is overwritten until last reachable r
            }
    }
     if (r_min < 0) {
        printf("z = %.0f mm: nothing reachable\n", z);
    } else {
        printf("z = %.0f mm: reach %d to %d mm\n", z, r_min, r_max);
    }
}

int main(void)
{
    ArmGeometry g = { 90.0f, 146.1f, 370.0f, 81.0f };  //H, L1, L2, L3 (L2 measured 19 Dec)
    float t[][4] = { // x, y, z (mm), pitch (deg)
        {250, 0, 0, -90}, {300, 0, 50, -90}, {200, 200, 20, -90},
        {0, 250, 100, -45}, {350, -100, 0, 0}, {400, 0, 0, -90}, {600, 0, 0, -90},
    };
    /* TODO: for each row: call ik_solve (convert pitch to radians).
       If it fails, print OUT_OF_REACH. Otherwise call fk_solve and
       print the 4 angles in degrees and the position error in mm.
       Count a FAIL if the error is 0.1 mm or more. Return the fail count. */

       int n = sizeof t / sizeof t[0];
        int fails=0;

       for (int i=0; i<n; i++) {
            JointAngles q; //holds answers/outputs
            int s = ik_solve(&g, t[i][0], t[i][1], t[i][2], t[i][3]*DEG2RAD, &q); //only converting 4th column since that is the only angle (pitch)
           
            if (s==0) {
                 printf ("\n%d %.2f %.2f %.2f %.2f\n", s, q.base/DEG2RAD, q.shoulder/DEG2RAD, q.elbow/DEG2RAD, q.wrist/DEG2RAD); //0 means ok and 1 means unreachable
                float fx,fy,fz;
                fk_solve(&g, &q, &fx, &fy, &fz);
                float dx=fx-t[i][0]; //checking for difference target and FK output
                float dy=fy-t[i][1];
                float dz=fz-t[i][2];
                float total_err=sqrtf((dx *dx)+(dy * dy) + (dz * dz));
                printf("error %.4f mm\n",total_err);
                    if (total_err>=0.1f) {
                    fails++;
                    }                       
            }                           
            else {                      
                printf("out of reach\n");
            }
        }                               
        printf("%d failures\n", fails);
        reach_sweep(&g, 21.0f);
        return fails;
       
       /*radian conversion can be done with /2*pi(), calling Ik for each row would be a for with i 
        being used as the row value, e.g. t[i][3] and then the ik would be called however many times needed
        print the 4 angles out using ? print loop?
        if error_mm>0.1 int fail + 1 and print fail.
       */
}


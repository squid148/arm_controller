/* test/test_ik.c   build: gcc -std=c99 -Wall -I.. test_ik.c ../ik.c -lm */
#include <stdio.h>
#include <math.h>
#include "ik.h"

int main(void)
{
    ArmGeometry g = { 90.0f, 146.1f, 300.0f, 81.0f };  //H, L1, L2, L3 
    float t[][4] = { /* x, y, z (mm), pitch (deg) */
        {250, 0, 0, -90}, {300, 0, 50, -90}, {200, 200, 20, -90},
        {0, 250, 100, -45}, {350, -100, 0, 0}, {400, 0, 0, -90}, {600, 0, 0, -90},
    };
    /* TODO: for each row: call ik_solve (convert pitch to radians).
       If it fails, print OUT_OF_REACH. Otherwise call fk_solve and
       print the 4 angles in degrees and the position error in mm.
       Count a FAIL if the error is 0.1 mm or more. Return the fail count. */
}
/* ik.h */
#ifndef IK_H
#define IK_H
#ifdef __cplusplus
extern "C" {
#endif

typedef struct { float base, shoulder, elbow, wrist; } JointAngles; /* radians */
typedef struct { float H, L1, L2, L3; } ArmGeometry;                 /* mm */

enum { IK_OK = 0, IK_OUT_OF_REACH = 1, IK_JOINT_LIMIT = 2 }; //State of cosine rule output D 

/* pitch = approach angle in radians, -pi/2 = pointing down */
int  ik_solve(const ArmGeometry *g, float x, float y, float z,
              float pitch, JointAngles *out);
void fk_solve(const ArmGeometry *g, const JointAngles *q,
              float *x, float *y, float *z);

#ifdef __cplusplus
}
#endif
#endif
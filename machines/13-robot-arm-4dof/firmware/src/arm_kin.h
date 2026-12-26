/* Kinematics and trajectories of the 4-DOF arm (base yaw, shoulder, elbow, wrist pitch).
 * Plain C, runs on the STM32 and on a PC. Lengths in mm, angles in rad.
 *
 * q[0] yaw about Z | q[1] shoulder elevation from horizontal | q[2] elbow, relative | q[3] wrist, relative
 * pitch = q1 + q2 + q3 is the tool angle from horizontal (-pi/2 points straight down). */
#pragma once
#define ARM_D1 95.0f      /* table to shoulder axis */
#define ARM_L1 120.0f
#define ARM_L2 120.0f
#define ARM_L3 130.0f     /* wrist axis to the centre of the gripper pads */

typedef struct { float x, y, z, pitch; } pose_t;
typedef enum { IK_OK = 0, IK_UNREACHABLE = -1, IK_LIMIT = -2 } ik_status_t;
extern const float arm_qmin[4], arm_qmax[4];

void        arm_fk(const float q[4], pose_t *p);
ik_status_t arm_ik(const pose_t *p, float q[4]);            /* elbow-up solution */

typedef struct { float q0[4], dq[4], T; } traj_t;           /* quintic, zero speed and acceleration at both ends */
void traj_plan(traj_t *t, const float from[4], const float to[4], float vmax, float amax);
int  traj_eval(const traj_t *t, float time, float q[4]);    /* returns 1 when finished */

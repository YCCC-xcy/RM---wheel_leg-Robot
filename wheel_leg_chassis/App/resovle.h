#ifndef RESOVE_H
#define RESOVE_H

//#include "leg_task.h"
//#include "chassis_task.h"

float LQRLegCalc(LegAllDate_t* LQRLeg, BodyData_t* LQRBody);
float LQRWheelCalc(chassis_move_t* LQRChassis, BodyData_t* LQRBody); 

extern void ForwardKinematicsSolution(LEGData_t* leg);
extern void Jacobian(float Fx, float Fy, LEGData_t* leg);


#endif

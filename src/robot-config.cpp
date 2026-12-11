#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

// VEXcode device constructors
controller Controller1 = controller(primary);
motor LF = motor(PORT3, ratio18_1, true);
motor LB = motor(PORT8, ratio18_1, true);
motor RB = motor(PORT5, ratio18_1, false);
motor RF = motor(PORT7, ratio18_1, false);
motor clamp = motor(PORT6, ratio36_1, false);
motor armMotorA = motor(PORT4, ratio18_1, false);
motor armMotorB = motor(PORT15, ratio18_1, true);
motor_group arm = motor_group(armMotorA, armMotorB);

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  // nothing to initialize
}
#include "vex.h"

// ---- START VEXCODE CONFIGURED DEVICES ----
// Robot Configuration:
// [Name]               [Type]        [Port(s)]
// Controller1          controller                    
// LF                   motor         3               
// LB                   motor         8               
// RB                   motor         5               
// RF                   motor         7               
// clamp                motor         6               
// arm                  motor_group   4, 15           
// ---- END VEXCODE CONFIGURED DEVICES ----

#include <cmath>
#include <algorithm>

using namespace vex;

competition Competition;

const double SQRT2 = std::sqrt(2.0);
const double DEADBAND = 5.0;
const double TURN_GAIN = 1.0;

//死區5%

double deadband(double x) {
    if(std::abs(x) <= DEADBAND) {
        return 0.0;
    }

    if(x > 0) {
        return (x - DEADBAND)
               / (100.0 - DEADBAND) * 100.0;
    }

    return (x + DEADBAND)
           / (100.0 - DEADBAND) * 100.0;
}

void drive(motor& mot, double pwr) {
    if(pwr > 0) {
        mot.spin(forward, pwr, percent);
    }
    else if(pwr < 0) {
        mot.spin(reverse, -pwr, percent);
    }
    else {
        mot.stop();
    }
}

//drivetrain

void driveChassis(double targetX,
                  double targetY,
                  double rotation) {

    double vx = targetX / SQRT2;
    double vy = targetY / SQRT2;

    rotation *= TURN_GAIN;

    double pwrLF = vy + vx + rotation;
    double pwrLB = vy - vx + rotation;
    double pwrRF = vy - vx - rotation;
    double pwrRB = vy + vx - rotation;

    double m = std::max({
        std::abs(pwrLB),
        std::abs(pwrLF),
        std::abs(pwrRB),
        std::abs(pwrRF)
    });

    if(m > 100.0) {
        pwrLB = pwrLB / m * 100.0;
        pwrLF = pwrLF / m * 100.0;
        pwrRB = pwrRB / m * 100.0;
        pwrRF = pwrRF / m * 100.0;
    }

    drive(LB, pwrLB);
    drive(LF, pwrLF);
    drive(RB, pwrRB);
    drive(RF, pwrRF);
}

void stopChassis() {
    LF.stop(brake);
    LB.stop(brake);
    RF.stop(brake);
    RB.stop(brake);
}

//Clamp

void controlClamp() {
    bool r1 = Controller1.ButtonR1.pressing();
    bool r2 = Controller1.ButtonR2.pressing();

    if(r1 && !r2) {
        clamp.spin(forward, 50, percent);
    }
    else if(r2 && !r1) {
        clamp.spin(reverse, 50, percent);
    }
    else {
        clamp.stop(hold);
    }
}

//arm

void drivearm() {
  bool r1 = Controller1.ButtonL1.pressing(); 
  bool r2 = Controller1.ButtonL2.pressing(); 

  if(r1 && !r2) {
    arm.spin(forward,50,percent);  
  }else if(r2 && !r1) {
    arm.spin(reverse, 50, percent);
  }
  else {
    arm.stop(hold);
  }
}

void driveForTime(double x, //傳入毫秒
                  double y,
                  double rotation,
                  int duration) {

    driveChassis(x, y, rotation);

    wait(duration, msec);

    stopChassis();
}

//----------以下是測試功能---------
void turnForAngle(double pwr, double angle) {

    const double K = 1000.0 * 30.0 / 90.0; // 這個k要拿實際結果算

    pwr = std::abs(pwr);

    if(pwr == 0 || angle == 0) return;

    int duration = std::round(K * std::abs(angle) / pwr);

    if(angle > 0) {
        driveForTime(0, 0, pwr, duration);
    }
    else {
        driveForTime(0, 0, -pwr, duration);
    }
}
//-----------------------------

void pre_auton() {
    vexcodeInit();
}

//-----------------以下仰賴為測試功能--------------
void tt() {
  bool t1 = Controller1.ButtonLeft.pressing(); 
  bool t2 = Controller1.ButtonRight.pressing(); 

  if(t1 && !t2) {
    turnForAngle(100,-90);   
  }else if(t2 && !t1) {
    turnForAngle(100,90); 
  }
}
//----------------------------------------------

//自動

void autonomous() {

    driveForTime(0, 30, 0, 500);

    stopChassis();
}

//手動

void usercontrol() {
    while(true) {

        double targetX =
            deadband(Controller1.Axis4.position());

        double targetY =
            deadband(Controller1.Axis3.position());

        double rotation =
            deadband(Controller1.Axis1.position());

        driveChassis(targetX, targetY, rotation);

        drivearm();  
        controlClamp();
        tt(); 
        wait(20, msec);
    }
}

//主函式
int main() {

    Competition.autonomous(autonomous);
    Competition.drivercontrol(usercontrol);

    pre_auton();

    while(true) {
        wait(100, msec);
    }
}
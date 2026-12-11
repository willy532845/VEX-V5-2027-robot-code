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

//這裡要測完再調參數
const double TURN_K = 1.5;

// 死區5%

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

// 馬達控制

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

// drivetrain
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

// 底盤停止

void stopChassis() {
    LF.stop(brake);
    LB.stop(brake);
    RF.stop(brake);
    RB.stop(brake);
}

// Clamp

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

// Arm

void drivearm() {
    bool l1 = Controller1.ButtonL1.pressing();
    bool l2 = Controller1.ButtonL2.pressing();

    if(l1 && !l2) {
        arm.spin(forward, 50, percent);
    }
    else if(l2 && !l1) {
        arm.spin(reverse, 50, percent);
    }
    else {
        arm.stop(hold);
    }
}

// ---------- Encoder ----------

// Encoder 歸零

void resetEncoders() {
    LF.setPosition(0, degrees);
    LB.setPosition(0, degrees);
    RF.setPosition(0, degrees);
    RB.setPosition(0, degrees);
}

//平均Encoder角度

double getTurnEncoder() {
    return (
          LF.position(degrees)
        + LB.position(degrees)
        - RF.position(degrees)
        - RB.position(degrees)
    ) / 4.0;
}

//定時控制

void driveForTime(double x,
                  double y,
                  double rotation,
                  int duration) {

    driveChassis(x, y, rotation);

    wait(duration, msec);

    stopChassis();
}

// ----------(測試功能))定角旋轉----------

void turnForAngle(double pwr, double angle) {

    pwr = std::min(std::abs(pwr), 100.0);

    if(pwr == 0 || angle == 0) {
        stopChassis();
        return;
    }

    //Encoder歸零
    resetEncoders();

    //目標角度
    double target = std::abs(angle) * TURN_K;

    double direction = 1.0;

    if(angle < 0) {
        direction = -1.0;
    }

    driveChassis(0, 0, direction * pwr);

    for(int i = 0; i < 300; i++) {

        if(!Competition.isEnabled()) {
            break;
        }

        double current = getTurnEncoder() * direction;

        if(current >= target) {
            break;
        }

        wait(10, msec);
    }

    stopChassis();
}

// ---------- 測試功能 ----------

void tt() {
    static bool lastLeft = false;
    static bool lastRight = false;

    bool t1 = Controller1.ButtonLeft.pressing();
    bool t2 = Controller1.ButtonRight.pressing();

    if(t1 && !lastLeft && !t2) {
        turnForAngle(20, -90);
    }

    else if(t2 && !lastRight && !t1) {
        turnForAngle(20, 90);
    }

    lastLeft = t1;
    lastRight = t2;
}
//-------------------------------------


//Init

void pre_auton() {
    vexcodeInit();
    resetEncoders();
}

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
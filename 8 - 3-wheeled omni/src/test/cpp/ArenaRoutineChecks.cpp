#include "Autonomous.h"
#include "TeleopControl.h"
#include "Sensors.h"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>




#ifdef ARENA_TEST_STANDALONE
#include <iostream>
#else
#include <gtest/gtest.h>
#endif
namespace {
#define REQUIRE_ARENA(expr) do { if (!(expr)) throw std::runtime_error(std::string("Line ")+std::to_string(__LINE__)+": "+#expr); } while (false)
bool Near(double a,double b,double tolerance=1e-6) { return std::fabs(a-b)<=tolerance; }
void SharpAnalogConversionAndValidity() {
  const auto oneVolt=SharpIrFromVoltage(1),twoVolts=SharpIrFromVoltage(2);
  REQUIRE_ARENA(oneVolt.valid && Near(oneVolt.distanceMM,554.52));
  REQUIRE_ARENA(twoVolts.valid && twoVolts.distanceMM>240 && twoVolts.distanceMM<242);
  REQUIRE_ARENA(oneVolt.distanceMM>twoVolts.distanceMM);
  for (double target:{101.0,200.0,400.0,600.0,799.0}) {
    const double voltage=std::pow(target/554.52,-1/1.2045);
    const auto reading=SharpIrFromVoltage(voltage);
    REQUIRE_ARENA(reading.valid && Near(reading.distanceMM,target));
    REQUIRE_ARENA(Near(reading.voltage,voltage));
  }
  for (double voltage:{-1.0,0.0,0.01,0.4,0.5,5.0,5.1,1e-300,
      std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    const auto reading=SharpIrFromVoltage(voltage);
    REQUIRE_ARENA(!reading.valid && reading.distanceMM==-1);
    REQUIRE_ARENA(std::isfinite(reading.voltage));
  }
  REQUIRE_ARENA(Near(SharpIrFromVoltage(0.4).voltage,0.4));
  // Nominal 60 mm is invalid before doubling but 120 mm is a valid final gap.
  const auto doubledIntoRange=SharpIrFromVoltage(std::pow(60/277.26,-1/1.2045));
  REQUIRE_ARENA(doubledIntoRange.valid && Near(doubledIntoRange.distanceMM,120));
  // Nominal 450 mm must instead reject after doubling to 900 mm.
  const auto doubledOutOfRange=SharpIrFromVoltage(std::pow(450/277.26,-1/1.2045));
  REQUIRE_ARENA(!doubledOutOfRange.valid && doubledOutOfRange.distanceMM==-1);
}
void YawRateUsesSensorSampleTime() {
  for (int sampleMS:{5,20,40}) for (int sign:{-1,1}) {
    YawRateEstimator rate;
    REQUIRE_ARENA(rate.Update(0,1000)==0);
    for (int sample=1;sample<=20;++sample) {
      const double yaw=sign*60.0*sample*sampleMS/1000;
      REQUIRE_ARENA(Near(rate.Update(yaw,1000+sample*sampleMS),sign*60));
      // Repeated robot-loop reads must retain the last measured rate.
      REQUIRE_ARENA(Near(rate.Update(yaw,1000+sample*sampleMS),sign*60));
    }
  }
  YawRateEstimator rate;
  rate.Update(179.4,1000);
  REQUIRE_ARENA(Near(rate.Update(-179.4,1020),60));
  REQUIRE_ARENA(Near(rate.Update(179.4,1040),-60));
  rate=YawRateEstimator{};
  rate.Update(0,std::numeric_limits<std::uint32_t>::max()-9);
  REQUIRE_ARENA(Near(rate.Update(1.2,10),60)); // timestamp rollover
  REQUIRE_ARENA(rate.Update(0,0)==0); // sensor restart, no spurious huge turn
  REQUIRE_ARENA(Near(rate.Update(-1.2,20),-60));
  REQUIRE_ARENA(rate.Update(-1.2,500)==0); // interrupted stream re-baselines
  REQUIRE_ARENA(Near(rate.Update(0,520),60));
  REQUIRE_ARENA(rate.Update(std::numeric_limits<double>::quiet_NaN(),540)==0);
  REQUIRE_ARENA(rate.Update(0,560)==0);
  // A 1.2 degree increment over 20 ms is 60 deg/s, NOT the legacy 1.2.
  rate=YawRateEstimator{}; rate.Update(0,1000);
  const double actualDps=rate.Update(1.2,1020);
  HeadingMotionControl corrected,legacyUnits;
  const double error=robot_geometry::Radians(5),old=robot_geometry::Radians(10);
  const double fast=corrected.Request(error,old,robot_geometry::Radians(actualDps),0.02);
  const double slow=legacyUnits.Request(error,old,robot_geometry::Radians(1.2),0.02);
  REQUIRE_ARENA(fast<=slow+1e-9); // enabled positive rate feedback can only reduce turn power
  if (navigation_config::HEADING_KI==0 && heading_control_config::HOLD_YAW_RATE_DAMPING==0 &&
      heading_control_config::HOLD_BRAKE_RESPONSE_S==0) {
    for (double dps:{-60.0,0.0,60.0}) {
      HeadingMotionControl angleOnly;
      REQUIRE_ARENA(Near(angleOnly.Request(error,old,robot_geometry::Radians(dps),0.02),slow));
    }
  }
}
void FixedCobraReferencesNeedNoCalibration() {
  const double white[4]={2.172852,1.005859,1.257324,2.868652};
  for (int boot=0;boot<3;++boot) {
    CobraCheck check; // exactly the active RobotSubsystem construction path
    LineReading reading; reading.communicationValid=true;
    for (int step=0;step<100;++step) {
      const double level=step%3==0?0:(step%3==1?0.6:1);
      for (int i=0;i<4;++i) reading.volts[i]=white[i]+level*(4.997559-white[i]);
      check.Update(reading,step*0.05); // no capture/file overrides
      REQUIRE_ARENA(check.Ready());
      for (int i=0;i<4;++i) {
        REQUIRE_ARENA(check.White(i)==white[i] && check.Black(i)==4.997559);
        REQUIRE_ARENA(Near(check.BlackLevel(i),level));
        REQUIRE_ARENA(check.IsBlack(i)==(level>=0.5));
      }
    }
  }
}
void AddPhysicalCounts(double (&counts)[3],double forward,double left,double turn) {
  const double mmPerCount=102*robot_geometry::PI/1464;
  const double wheel[3]={-std::sqrt(3.0)/2*forward+0.5*left+159.74*turn,
      -left+159.74*turn,std::sqrt(3.0)/2*forward+0.5*left+159.74*turn};
  // Installed raw counts increase for CW rolling, opposite canonical travel.
  for (int i=0;i<3;++i) counts[i]-=wheel[i]/mmPerCount;
}
void ClockwiseRawCountsMatchOdometryAndWheelMonitor() {
  for (double rawDirection:{-1.0,1.0}) {
    // Positive raw increments are the observed CLOCKWISE chassis rotation.
    // Deliberately do not derive this input sign from production configuration.
    drive_kinematics::EncoderGyroOdometry odometry;
    WheelDriveController drive;
    double counts[3]={};
    const double speed=-rawDirection*150,rate=speed/159.74;
    const double requested[3]={speed,speed,speed};
    odometry.Reset({500,500,0},counts,0);
    for (int tick=1;tick<=50;++tick) {
      for (int i=0;i<3;++i) counts[i]+=rawDirection*150*0.02/(102*robot_geometry::PI/1464);
      drive.Update(requested,counts,0.02,0.9);
      REQUIRE_ARENA(!drive.HasFault());
      REQUIRE_ARENA(odometry.Update(counts,rate*tick*0.02*180/robot_geometry::PI,
          rate*180/robot_geometry::PI,0.02));
    }
    for (int i=0;i<3;++i) REQUIRE_ARENA(Near(drive.MeasuredMMps(i),speed,0.01));
    REQUIRE_ARENA(Near(odometry.Pose().x_MM,500) && Near(odometry.Pose().y_MM,500));
    REQUIRE_ARENA(Near(odometry.Pose().headingRad,rate));
  }
}
void KinematicsUsesWheelProjectionAndSingleCountConversion() {
  REQUIRE_ARENA(Near(localization_config::ENCODER_MM_PER_COUNT,0.218881455373059,1e-9));
  for (double forward:{-1000.0,0.0,1000.0}) for (double left:{-1000.0,0.0,1000.0}) {
    const double turn=0.3;
    double counts[3]={},wheel[3]; AddPhysicalCounts(counts,forward,left,turn);
    for (int i=0;i<3;++i) wheel[i]=counts[i]*localization_config::WHEEL_ENCODER_SIGN[i]*
        localization_config::ENCODER_MM_PER_COUNT;
    double actualForward=0,actualLeft=0;
    REQUIRE_ARENA(drive_kinematics::BodyDisplacement(wheel,turn,actualForward,actualLeft));
    REQUIRE_ARENA(Near(actualForward,forward) && Near(actualLeft,left));
    for (int i=0;i<3;++i)
      REQUIRE_ARENA(Near(wheel[i],drive_kinematics::WheelSpeedMMps(i,
          forward,left,turn)));
  }
}
void EncoderDistanceDoesNotDependOnTickRate() {
  for (double dt:{0.01,0.02,0.05}) for (double direction:{-1.0,1.0}) {
    drive_kinematics::EncoderGyroOdometry odometry;
    double counts[3]={}; odometry.Reset({0,0,0},counts,137);
    for (int tick=0;tick<int(std::round(5/dt));++tick) {
      AddPhysicalCounts(counts,direction*200*dt,0,0);
      REQUIRE_ARENA(odometry.Update(counts,137,0,dt));
    }
    REQUIRE_ARENA(Near(odometry.Pose().y_MM,direction*1000));
    REQUIRE_ARENA(Near(odometry.Pose().x_MM,0) && Near(odometry.Pose().headingRad,0));
  }
  drive_kinematics::EncoderGyroOdometry odometry;
  double counts[3]={}; odometry.Reset({0,0,0},counts,-172);
  const double periods[4]={0.01,0.03,0.02,0.04};
  for (int tick=0;tick<200;++tick) {
    const double dt=periods[tick%4]; AddPhysicalCounts(counts,200*dt,0,0);
    REQUIRE_ARENA(odometry.Update(counts,-172,0,dt));
  }
  REQUIRE_ARENA(Near(odometry.Pose().y_MM,1000));
  // CAN counts can arrive in bursts. Repeated cached values cannot create or
  // erase distance; all increments are consumed once on their arrival.
  counts[0]=counts[1]=counts[2]=0; odometry.Reset({0,0,0},counts,0);
  double truth[3]={};
  for (int tick=1;tick<=300;++tick) {
    AddPhysicalCounts(truth,200*0.02,0,0);
    if (tick%3==0) for (int i=0;i<3;++i) counts[i]=std::round(truth[i]);
    REQUIRE_ARENA(odometry.Update(counts,0,0,0.02));
  }
  REQUIRE_ARENA(Near(odometry.Pose().y_MM,1200,0.3));
  // Even very small valid increments survive; no stationary velocity filter
  // discards low-speed motion from the encoder distance.
  counts[0]=counts[1]=counts[2]=0; odometry.Reset({0,0,0},counts,0);
  for (int tick=0;tick<100;++tick) {
    ++counts[0]; --counts[2]; REQUIRE_ARENA(odometry.Update(counts,0,0,0.1));
  }
  REQUIRE_ARENA(Near(odometry.Pose().y_MM,
      200*localization_config::ENCODER_MM_PER_COUNT/std::sqrt(3.0)));
}
void GyroRelativeHeadingAndCurvedTravel() {
  for (double dt:{0.01,0.02,0.05}) {
    drive_kinematics::EncoderGyroOdometry odometry;
    double counts[3]={}; odometry.Reset({0,0,0},counts,170);
    double elapsed=0;
    for (int tick=0;tick<int(std::round(4/dt));++tick) {
      elapsed+=dt; AddPhysicalCounts(counts,200*dt,0,0.3*dt);
      const double yaw=robot_geometry::Wrap(robot_geometry::Radians(170)+0.3*elapsed)*180/robot_geometry::PI;
      REQUIRE_ARENA(odometry.Update(counts,yaw,0.3*180/robot_geometry::PI,dt));
    }
    REQUIRE_ARENA(Near(odometry.Pose().y_MM,200/0.3*std::sin(1.2)));
    REQUIRE_ARENA(Near(odometry.Pose().x_MM,-200/0.3*(1-std::cos(1.2))));
    REQUIRE_ARENA(Near(odometry.Pose().headingRad,1.2));
  }
  drive_kinematics::EncoderGyroOdometry odometry;
  double counts[3]={}; odometry.Reset({950,900,0},counts,137);
  for (int tick=1;tick<=50;++tick) {
    AddPhysicalCounts(counts,0,0,robot_geometry::PI/100);
    REQUIRE_ARENA(odometry.Update(counts,137+90*tick/50.0,90,0.02));
  }
  REQUIRE_ARENA(Near(odometry.Pose().x_MM,950) && Near(odometry.Pose().y_MM,900));
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,robot_geometry::PI/2));
  odometry.Reset({0,0,0},counts,137);
  REQUIRE_ARENA(odometry.Update(counts,137,30,0.02));
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,0)); // no extra gyro-rate integration
  const double fixedOffset=odometry.HeadingOffsetRad();
  REQUIRE_ARENA(odometry.Update(counts,137,4.0/60,0.02)); // reported 4 deg/min rate is not integrated twice
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,0) && odometry.HeadingOffsetRad()==fixedOffset);
  REQUIRE_ARENA(odometry.Update(counts,138,0,0.02)); // yaw angle itself changes: preserve that measured change
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,robot_geometry::Radians(1)) && odometry.HeadingOffsetRad()==fixedOffset);
  REQUIRE_ARENA(odometry.Update(counts,137,0,0.2) && odometry.Healthy());
  REQUIRE_ARENA(!odometry.Update(counts,137,0,0.6) && !odometry.Healthy());
  REQUIRE_ARENA(Near(odometry.Pose().x_MM,0));
  odometry.Reset({0,0,0},counts,137); counts[0]=std::numeric_limits<double>::quiet_NaN();
  REQUIRE_ARENA(!odometry.Update(counts,137,0,0.02));
}
void EncoderGyroOdometryChecks() {
  KinematicsUsesWheelProjectionAndSingleCountConversion();
  EncoderDistanceDoesNotDependOnTickRate(); GyroRelativeHeadingAndCurvedTravel();
  drive_kinematics::EncoderGyroOdometry autonomous;
  drive_kinematics::TeleopPoseTelemetry manual;
  drive_kinematics::TeleopPoseTelemetry manualWithoutAcceleration;
  double counts[3]={};
  autonomous.Reset({0,0,0},counts,0); manual.Reset({0,0,0},counts,0,0,0);
  manualWithoutAcceleration.Reset({0,0,0},counts,0,0,0);
  AddPhysicalCounts(counts,100*0.02,0,0);
  REQUIRE_ARENA(autonomous.Update(counts,0,0,0.02));
  REQUIRE_ARENA(manual.Update(counts,0,0,0.1,0,0.02));
  REQUIRE_ARENA(manualWithoutAcceleration.Update(counts,0,0,0,0,0.02));
  REQUIRE_ARENA(manual.Pose().y_MM>manualWithoutAcceleration.Pose().y_MM); // legacy display still uses acceleration
  REQUIRE_ARENA(Near(autonomous.Pose().y_MM,2));
  const auto before=manual.Pose();
  REQUIRE_ARENA(autonomous.Update(counts,0,30,0.02));
  REQUIRE_ARENA(Near(manual.Pose().x_MM,before.x_MM));
  REQUIRE_ARENA(Near(autonomous.Pose().headingRad,0));
}
void TitanOutputFloorPolarityAndQuantization() {
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  const int floorPercent=static_cast<int>(std::ceil(floor*100-1e-9));
  for (double cap:{0.01,0.15,0.159,0.25,0.9,1.0}) for (int n=-2000;n<=2000;++n) {
    const double demand=n/2000.0;
    const int percent=motor_output::TitanPercent(demand,cap);
    const double argument=motor_output::TitanSetArgument(percent);
    REQUIRE_ARENA(static_cast<int>(std::fabs(argument*100))==std::abs(percent));
    REQUIRE_ARENA(std::abs(percent)<=static_cast<int>(std::floor(cap*100+1e-9)));
    REQUIRE_ARENA(std::fabs(percent/100.0-std::max(-cap,std::min(cap,demand)))<=0.010001);
  }
  REQUIRE_ARENA(motor_output::TitanPercent(0.04,0.9)==4); // raw quantizer; wheel boundary applies the floor
  REQUIRE_ARENA(motor_output::TitanPercent(0,0.9)==0);
  REQUIRE_ARENA(motor_output::TitanPercent(std::numeric_limits<double>::quiet_NaN(),0.9)==0);
  REQUIRE_ARENA(motor_output::TitanPercent(0.3,0)==0);
  REQUIRE_ARENA(motor_output::WheelTitanPercent(-1,0.4,0.9)==0);
  REQUIRE_ARENA(motor_output::WheelTitanPercent(3,0.4,0.9)==0);
  for (int i=0;i<3;++i) {
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,0,0.9)==0);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,std::numeric_limits<double>::quiet_NaN(),0.9)==0);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,0.4,0)==0);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,1,0.25)==-25);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,0.000001,0.9)==-floorPercent);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,-0.04,0.9)==floorPercent);
    REQUIRE_ARENA(motor_output::WheelTitanPercent(i,1,floor-0.00001)==0);
    for (double cap:{0.01,floor-0.00001,floor,floor+0.009,0.25,0.9}) for (int n=-2000;n<=2000;++n) {
      const int percent=motor_output::WheelTitanPercent(i,n/2000.0,cap);
      REQUIRE_ARENA(percent==0 || std::abs(percent)>=floorPercent);
      REQUIRE_ARENA(std::abs(percent)<=static_cast<int>(std::floor(cap*100+1e-9)));
      REQUIRE_ARENA(static_cast<int>(std::fabs(motor_output::TitanSetArgument(percent)*100))==std::abs(percent));
      if (n==0 || cap<floor) REQUIRE_ARENA(percent==0);
      else REQUIRE_ARENA(n*percent<0); // installed polarity, including tiny commands
    }
  }
  WheelDriveController drive;
  const double demand[3]={-120,-120,240},counts[3]={};
  drive.Update(demand,counts,0.02,0.9);
  for (int i=0;i<3;++i) REQUIRE_ARENA(Near(drive.Output(i),demand[i]/localization_config::MAX_WHEEL_SPEED_MMPS));
  REQUIRE_ARENA(localization_config::WHEEL_TITAN_PORT[0]==0 && localization_config::WHEEL_TITAN_PORT[1]==1 && localization_config::WHEEL_TITAN_PORT[2]==2);
  double sideways[3]={-0.01,0.02,-0.01};
  motor_output::PrepareAutonomousVector(sideways,0.9);
  REQUIRE_ARENA(Near(sideways[0],-floor) && Near(sideways[1],2*floor) && Near(sideways[2],-floor));
  REQUIRE_ARENA(Near(sideways[0]+sideways[1]+sideways[2],0));
  double cancellation[3]={0.3,0.0003,-0.2997};
  motor_output::PrepareAutonomousVector(cancellation,0.9);
  REQUIRE_ARENA(Near(cancellation[0],0.3)); // never amplify a tiny residual into a 90% peak
  // Verify actual vectors independently of production's trigonometry/inverse.
  for (double f:{-100.0,0.0,100.0}) for (double l:{-100.0,0.0,100.0}) for (double yaw:{-0.5,0.0,0.5}) {
    const double expected[3]={-std::sqrt(3.0)/2*f+0.5*l+159.74*yaw,-l+159.74*yaw,
        std::sqrt(3.0)/2*f+0.5*l+159.74*yaw};
    for (int i=0;i<3;++i) REQUIRE_ARENA(Near(drive_kinematics::WheelSpeedMMps(i,f,l,yaw),expected[i]));
    const double physicalForward=(expected[2]-expected[0])/std::sqrt(3.0);
    const double physicalLeft=(expected[0]+expected[2]-2*expected[1])/3;
    const double physicalYaw=(expected[0]+expected[1]+expected[2])/(3*159.74);
    REQUIRE_ARENA(Near(physicalForward,f) && Near(physicalLeft,l) && Near(physicalYaw,yaw));
    // Exercise the same final electrical mapping used by Hardware. Installed
    // motors rotate opposite the CCW tangent for positive electrical duty,
    // independently established by the user's all-directions Teleop test.
    WheelDriveController mapped;
    double requested[3],actual[3],floored[3];
    for (int i=0;i<3;++i) requested[i]=drive_kinematics::WheelSpeedMMps(i,f,l,yaw);
    mapped.Update(requested,counts,0.02,0.9);
    REQUIRE_ARENA(!mapped.HasFault());
    for (int i=0;i<3;++i) {
      const double electrical=motor_output::WheelTitanPercent(i,mapped.Output(i),0.9)/100.0;
      actual[i]=-electrical*localization_config::MAX_WHEEL_SPEED_MMPS;
      const double runningSpeed=floor*localization_config::MAX_WHEEL_SPEED_MMPS;
      floored[i]=std::fabs(expected[i])<=0.5?0:
          (expected[i]<0?-1:1)*std::max(runningSpeed,std::fabs(expected[i]));
    }
    // Below the running floor, individual wheel ratios change. Independently
    // check the resulting chassis twist rather than assume ideal requested speed.
    REQUIRE_ARENA(Near((actual[2]-actual[0])/std::sqrt(3.0),(floored[2]-floored[0])/std::sqrt(3.0),4.1));
    REQUIRE_ARENA(Near((actual[0]+actual[2]-2*actual[1])/3,(floored[0]+floored[2]-2*floored[1])/3,4.1));
    REQUIRE_ARENA(Near((actual[0]+actual[1]+actual[2])/(3*159.74),(floored[0]+floored[1]+floored[2])/(3*159.74),0.019));
  }
}
void FixedCobraRejectsDisconnectedAndInvalidReadings() {
  CobraCheck check; LineReading reading;
  check.Update(reading,0); REQUIRE_ARENA(check.Ready() && !check.VoltagesValid());
  REQUIRE_ARENA(check.BlackLevel(1)==-1);
  reading.communicationValid=true;
  for (int i=0;i<4;++i) reading.volts[i]=check.White(i);
  check.Update(reading,0.05); REQUIRE_ARENA(check.VoltagesValid() && check.BlackLevel(1)==0);
  reading.volts[2]=std::numeric_limits<double>::quiet_NaN(); check.Update(reading,0.10);
  REQUIRE_ARENA(!check.VoltagesValid() && !check.ChannelReadingValid(2) && check.BlackLevel(1)==-1);
}
// Exercise the real mixer and whole-percent CAN conversion with independent
// chassis equations. The configured electrical floor is included.
NavigationInput MvpReference(GoalNavigationRoutine& nav) {
  NavigationInput in; in.driveOutputsZero=true; in.stoppedSince=0;
  in.motion={{950,900,0},0.1,0.02,true,false,false,0};
  in.rangeMM[0]=187; in.rangeMM[1]=367; in.valid[0]=in.valid[1]=true;
  in.stamp[0]=in.stamp[1]=0.1;
  PoseInitialization settings; settings.xMM=0; settings.yMM=0; settings.setHeading=true; settings.headingDeg=0;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.NeedsPoseReset());
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  REQUIRE_ARENA(Near(in.motion.pose.x_MM,250) && Near(in.motion.pose.y_MM,450));
  return in;
}
void MvpStartReferenceAndStop() {
  GoalNavigationRoutine nav; NavigationInput in; in.driveOutputsZero=true; in.stoppedSince=0;
  REQUIRE_ARENA(!nav.StartGoal({250,700,0},in));
  PoseInitialization settings; settings.xMM=0; settings.yMM=0; settings.setHeading=true; settings.headingDeg=0;
  REQUIRE_ARENA(nav.InitializePose(settings)); in.motion={{0,0,0},0.1,0.02,true,false,false,0};
  for (int tick=0;tick<100;++tick) {in.motion.now+=0.02;nav.Update(in);}
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::ReferenceReady && nav.Forward()==0);
  in=MvpReference(nav);
  REQUIRE_ARENA(!nav.StartGoal({-1,700,0},in));
  REQUIRE_ARENA(!nav.StartGoal({250,700,std::numeric_limits<double>::quiet_NaN()},in));
  REQUIRE_ARENA(nav.StartGoal({250,700,0},in));
  REQUIRE_ARENA(!nav.StartGoal({1500,1500,1},in) && nav.Goal().x_MM==250 && nav.Goal().y_MM==700);
  in.motion.stopRequested=true; nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Aborted && nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
  in.motion.stopRequested=false; nav.Update(in);
  REQUIRE_ARENA(nav.Forward()==0 && !nav.IsRunning());
  REQUIRE_ARENA(nav.StartGoal({250,700,0},in));
  in.motion.healthy=false; nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Fault && nav.Forward()==0 && nav.Yaw()==0);
  in.motion.healthy=true;
  REQUIRE_ARENA(nav.StartGoal({250,700,0},in));
  in.motion.now+=120; nav.Update(in);
  REQUIRE_ARENA(nav.IsRunning()); // no arbitrary task deadline
  nav.Abort();
}
// Clear-floor tests of the real odometry, controller, electrical mapping and
// motor lag. An operator, not this MVP, chooses obstacle-free arena segments.
void FlexibleInitializationChecks() {
  NavigationInput in; in.driveOutputsZero=true; in.stoppedSince=0; in.motion={{333,444,0.3},1,0.02,true,false,false,0};
  GoalNavigationRoutine nav; PoseInitialization settings;
  settings.setHeading=true; settings.headingDeg=-90;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.NeedsPoseReset() && nav.NeedsHeadingReset());
  REQUIRE_ARENA(Near(nav.RequestedPose().x_MM,333) && Near(nav.RequestedPose().y_MM,444));
  REQUIRE_ARENA(Near(nav.RequestedPose().headingRad,-robot_geometry::PI/2));
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  // X-only uses the west-facing rear-left sonar at heading -90; Y stays EXACTLY 444.
  settings=PoseInitialization{}; settings.xMM=0;
  in.valid[1]=true; in.rangeMM[1]=217; in.stamp[1]=1;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.NeedsPoseReset() && !nav.NeedsHeadingReset());
  REQUIRE_ARENA(Near(nav.RequestedPose().x_MM,300) && nav.RequestedPose().y_MM==444);
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  // Symmetric Y-only: south-facing RIGHT IR, preserving X and the gyro frame.
  settings=PoseInitialization{}; settings.yMM=0;
  in.valid[2]=true; in.rangeMM[2]=337; in.stamp[2]=1;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.NeedsPoseReset() && !nav.NeedsHeadingReset());
  REQUIRE_ARENA(nav.RequestedPose().x_MM==300 && Near(nav.RequestedPose().y_MM,400));
  REQUIRE_ARENA(nav.RequestedPose().headingRad==in.motion.pose.headingRad);
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  // Changing a named area's default heading must select different sensors.
  in.motion.pose={950,900,0}; settings.xMM=0; settings.setHeading=true; settings.headingDeg=-90;
  settings.useArea=true; settings.areaPose={300,400,0};
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(Near(nav.RequestedPose().x_MM,300) && Near(nav.RequestedPose().y_MM,400));
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  // No requested axes/heading: no pose component changes, even with valid sensor returns.
  settings=PoseInitialization{};
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(!nav.NeedsHeadingReset() && nav.RequestedPose().x_MM==300 && nav.RequestedPose().y_MM==400);
  REQUIRE_ARENA(nav.RequestedPose().headingRad==in.motion.pose.headingRad); nav.ConfirmReference();
  // A requested numeric heading applies even while the selected X reading is invalid.
  settings.xMM=2000; settings.setHeading=true; settings.headingDeg=90;
  for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::ReferenceReady && nav.NeedsHeadingReset());
  REQUIRE_ARENA(nav.NeedsPoseReset() && Near(nav.RequestedPose().headingRad,robot_geometry::PI/2));
  REQUIRE_ARENA(nav.RequestedPose().x_MM==300 && nav.RequestedPose().y_MM==400);
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  REQUIRE_ARENA(nav.HasReference() && !nav.NeedsHeadingReset());
  in.valid[1]=true; in.rangeMM[1]=1217; in.stamp[1]=1;
  settings.setHeading=false; REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.NeedsPoseReset() && !nav.NeedsHeadingReset());
  REQUIRE_ARENA(Near(nav.RequestedPose().x_MM,700) && nav.RequestedPose().y_MM==400); nav.ConfirmReference();
  settings.xMM=std::numeric_limits<double>::quiet_NaN(); REQUIRE_ARENA(!nav.InitializePose(settings));
  settings.xMM=2001; REQUIRE_ARENA(!nav.InitializePose(settings));
  settings.xMM=0; settings.setHeading=true; settings.headingDeg=std::numeric_limits<double>::quiet_NaN(); REQUIRE_ARENA(!nav.InitializePose(settings));
}
void IntermediatePoseToleranceChecks() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,700,robot_geometry::Radians(-90)}}));
  in.motion.pose={250,700,0}; nav.Update(in);
  REQUIRE_ARENA(nav.LegIndex()==1 && std::hypot(nav.Forward(),nav.Left())>0 && nav.Yaw()<0); // keep translating with a late heading
  nav.Abort(); in.motion.pose={250,450,0}; REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,700,robot_geometry::Radians(-90)}}));
  in.motion.pose={276,700,robot_geometry::Radians(-90)}; nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==0);
  in.motion.pose={274,700,robot_geometry::Radians(-81)}; nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==1);
  nav.Abort(); in.motion.pose={250,450,0};
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,700,robot_geometry::Radians(0)}}));
  in.motion.pose={250,735,0}; nav.Update(in);
  REQUIRE_ARENA(nav.LegIndex()==1 && nav.Forward()>0); // a sample can cross the passing circle without chasing the old point
  nav.Abort(); in.motion.pose={250,450,robot_geometry::Radians(179)};
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,450,robot_geometry::Radians(-179)}})); nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==1);
  nav.Abort(); in.motion.pose={250,450,0};
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,450,robot_geometry::Radians(90)},{250,700,robot_geometry::Radians(90)}}));
  nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==0 && nav.Yaw()>0); // in-place intermediate heading
  in.motion.pose.headingRad=robot_geometry::PI/2; nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==1);
  in.motion.pose={250,700,0}; nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==2 && Near(nav.Yaw(),0)); // final leg now uses goal heading 0
}
void ContinuousGoalPoseChecks() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.StartGoal({250,1200,robot_geometry::PI/2},in)); nav.Update(in);
  REQUIRE_ARENA(nav.Forward()>0 && nav.Yaw()>0); // final heading begins DURING translation
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Driving);
  nav.Abort(); in.motion.pose={250,1050,robot_geometry::Radians(-3)};
  REQUIRE_ARENA(nav.StartGoal({250,1200,0},in)); nav.Update(in);
  REQUIRE_ARENA(nav.Forward()>0 && nav.Yaw()>0);
  REQUIRE_ARENA(nav.Yaw()<=navigation_config::MAX_YAW_RATE_RADPS);
  in.motion.pose.y_MM=990; nav.Update(in); // beyond 200 mm again: final tolerance must not loosen
  REQUIRE_ARENA(nav.Yaw()>0 && nav.Forward()>0);
  nav.Abort(); in.motion.pose={250,1200,robot_geometry::Radians(-3)};
  REQUIRE_ARENA(nav.StartGoal({250,1200,0},in)); nav.Update(in);
  REQUIRE_ARENA(Near(nav.Forward(),0) && Near(nav.Left(),0) && nav.Yaw()>0);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Driving); // no stop/turn state handoff
}
void ClearancePassRequiresItsHeadingTolerance() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  const double target=robot_geometry::Radians(-90),tolerance=robot_geometry::Radians(10);
  in.motion.pose={500,850,robot_geometry::Radians(-78)};
  REQUIRE_ARENA(nav.StartGoal({1500,850,target},in,{{500,850,target}},-1,-1,false,{tolerance}));
  nav.Update(in);
  REQUIRE_ARENA(nav.LegIndex()==0 && nav.GetState()==GoalNavigationRoutine::State::Driving && nav.Yaw()<0);
  REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0); // XY is already inside the same 25 mm gate
  in.motion.pose.headingRad=robot_geometry::Radians(-81);
  in.motion.now+=0.02; nav.Update(in);
  REQUIRE_ARENA(nav.LegIndex()==1 && std::hypot(nav.Forward(),nav.Left())>0);
}
void MinimumYawAndStationaryCorrectionChecks() {
  HeadingMotionControl yaw;
  const double minimum=navigation_config::MIN_YAW_RATE_RADPS,maximum=navigation_config::MAX_YAW_RATE_RADPS;
  const double tolerance=heading_control_config::HEADING_TOLERANCE_RAD;
  const double withoutRate=yaw.Request(robot_geometry::Radians(2),0,0,0.02,tolerance,1,maximum,minimum,0);
  REQUIRE_ARENA(withoutRate>0 && withoutRate>=minimum && withoutRate<=maximum);
  yaw.Reset();
  REQUIRE_ARENA(yaw.Request(0.5*tolerance,minimum,0,0.02,tolerance,1,maximum,minimum)==0);
  yaw.Reset();
  const double withRate=yaw.Request(robot_geometry::Radians(2),0,robot_geometry::Radians(40),0.02,tolerance,1,maximum,minimum,0);
  REQUIRE_ARENA(withRate<=withoutRate+1e-9);
  if (heading_control_config::HOLD_YAW_RATE_DAMPING==0 && heading_control_config::HOLD_BRAKE_RESPONSE_S==0)
    REQUIRE_ARENA(Near(withRate,withoutRate));
  StationaryYawCorrection correction;
  double counts[3]={};
  correction.Update(0,0,counts,true,true);
  correction.Update(0.03,0.5,counts,true,true);
  correction.Update(0.06,1,counts,true,true);
  const double held=correction.Update(0.09,1.5,counts,true,true);
  REQUIRE_ARENA(correction.Holding());
  REQUIRE_ARENA(Near(correction.Update(0.12,2,counts,true,true),held));
  const double bias=correction.CorrectionDegrees();
  // Even very slow commanded motion passes through immediately.
  const double turning=correction.Update(0.121,2.02,counts,false,true);
  REQUIRE_ARENA(!correction.Holding() && turning>held && Near(correction.CorrectionDegrees(),bias));
  counts[0]+=1;
  REQUIRE_ARENA(correction.Update(0.122,2.04,counts,true,true)>turning && !correction.Holding());
  REQUIRE_ARENA(correction.Update(1.122,2.06,counts,true,true)>turning+0.9 && !correction.Holding());
  REQUIRE_ARENA(Near(correction.CorrectionDegrees(),bias));
  correction.Clear(); REQUIRE_ARENA(!correction.Holding() && correction.CorrectionDegrees()==0);
}

void ContinuousTransitChecks() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.StartGoal({250,1200,0},in,{{250,700,robot_geometry::Radians(0)},{250,950,robot_geometry::Radians(0)}}));
  double oldForward=0,oldLeft=0; unsigned transitions=0;
  for (int tick=1;tick<=110;++tick) {
    in.motion.now=0.1+tick*0.02; in.motion.pose.y_MM=450+tick*5;
    in.forwardMMps=250;
    const auto oldLeg=nav.LegIndex(); nav.Update(in);
    REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Driving);
    const double change=std::hypot(nav.Forward()-oldForward,nav.Left()-oldLeft);
    REQUIRE_ARENA(change<=navigation_config::ACCEL_MMPS2*0.02+1e-6);
    if (nav.LegIndex()>oldLeg) {
      ++transitions;
      REQUIRE_ARENA(nav.Forward()>0 && nav.Forward()>=oldForward-navigation_config::ACCEL_MMPS2*0.02-1e-6);
    }
    oldForward=nav.Forward(); oldLeft=nav.Left();
  }
  REQUIRE_ARENA(transitions==2);
}
void TravelWallSupportChecks() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  in.motion.pose={280,450,0};
  for (auto& valid:in.valid) valid=false;
  in.valid[0]=true; in.rangeMM[0]=187;
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in));
  RobotPose control;
  for (int sample=0;sample<3;++sample) {
    in.motion.now+=0.05; in.stamp[0]=in.motion.now;
    control=nav.ObserveDrivingPose(in);
    REQUIRE_ARENA(Near(control.x_MM,sample<2?280:275));
  }
  in.motion.now+=0.02; control=nav.ObserveDrivingPose(in);
  REQUIRE_ARENA(Near(control.x_MM,275)); // cached observation cannot accumulate drift
  in.motion.now+=0.05; in.stamp[0]=in.motion.now; in.rangeMM[0]=150;
  REQUIRE_ARENA(Near(nav.ObserveDrivingPose(in).x_MM,275)); // inconsistent single return ignored
  in.driveOutputsZero=false;
  REQUIRE_ARENA(nav.BeginStoppedReference(in,0,-1));
  nav.Update(in);
  REQUIRE_ARENA(!nav.NeedsPositionCorrection()); // no global reset while moving
  in.driveOutputsZero=true; in.stoppedSince=in.motion.now;
  in.rangeMM[0]=187;
  for (int sample=0;sample<40 && !nav.NeedsPositionCorrection();++sample) {
    in.motion.now+=0.05; in.stamp[0]=in.motion.now; nav.Update(in);
  }
  REQUIRE_ARENA(nav.NeedsPositionCorrection());
  const auto correction=nav.PositionCorrection();
  REQUIRE_ARENA(Near(correction.x,-30) && correction.y==0);
  in.motion.pose.x_MM+=correction.x;
  nav.ConfirmPositionCorrection();
  REQUIRE_ARENA(nav.PositionCorrection().x==0); // cannot apply the same return twice
  in.motion.now+=0.05; in.stamp[0]=in.motion.now;
  REQUIRE_ARENA(Near(nav.ObserveDrivingPose(in).x_MM,250)); // no old residual survives the commit
}
void BoundedLateSamplesKeepOdometryAndAutoDriveHealthy() {
  const RobotPose initial={547,828,robot_geometry::Radians(34.9)};
  drive_kinematics::EncoderGyroOdometry odometry;
  double counts[3]={}; odometry.Reset(initial,counts,137);
  double elapsed=0;
  for (double dt:{0.02,0.18,0.02,0.12,0.02}) {
    elapsed+=dt; AddPhysicalCounts(counts,200*dt,40*dt,0.1*dt);
    REQUIRE_ARENA(odometry.Update(counts,137+0.1*elapsed*180/robot_geometry::PI,0.1*180/robot_geometry::PI,dt));
    REQUIRE_ARENA(odometry.Healthy() && Near(odometry.ForwardSpeed(),200) && Near(odometry.LeftSpeed(),40));
  }
  const double a=robot_geometry::ArenaAngle(initial.headingRad),vx=200*std::cos(a)-40*std::sin(a),vy=200*std::sin(a)+40*std::cos(a);
  REQUIRE_ARENA(Near(odometry.Pose().x_MM,initial.x_MM+(vx*std::sin(0.1*elapsed)+vy*(std::cos(0.1*elapsed)-1))/0.1));
  REQUIRE_ARENA(Near(odometry.Pose().y_MM,initial.y_MM+(vx*(1-std::cos(0.1*elapsed))+vy*std::sin(0.1*elapsed))/0.1));
  WheelDriveController automatic,manual;
  double desired[3]={-200,0,200},baseline[3]={};
  automatic.UpdateAutonomous(desired,baseline,0.02,0.9);
  automatic.UpdateAutonomous(desired,counts,0.18,0.9);
  REQUIRE_ARENA(!automatic.HasFault() && automatic.Output(0)<0 && automatic.Output(2)>0);
  automatic.UpdateAutonomous(desired,counts,0.02,0.9); REQUIRE_ARENA(!automatic.HasFault());
  manual.Update(desired,counts,0.18,0.9); REQUIRE_ARENA(manual.HasFault());
  automatic.UpdateAutonomous(desired,counts,0.6,0.9); REQUIRE_ARENA(automatic.HasFault());
  automatic.UpdateAutonomous(desired,counts,0.18,0.9); REQUIRE_ARENA(automatic.HasFault()); // never clear a genuine latched fault
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  in.motion.pose=initial; for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.StartGoal({900,900,0},in));
  in.motion.now+=0.18; in.motion.dt=0.18; in.motion.pose=odometry.Pose(); nav.Update(in);
  REQUIRE_ARENA(nav.IsRunning());
  in.motion.dt=0.02; in.motion.now+=0.02; nav.Update(in); REQUIRE_ARENA(nav.IsRunning());
}
void HealthFailuresIdentifyTheirActualSource() {
  for (const std::string issue:{"IMU disconnected","IMU is calibrating","Control Station disconnected","Odometry: Encoder sample is not finite"}) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    REQUIRE_ARENA(nav.StartGoal({250,950,0},in));
    in.motion.healthy=false; in.healthIssue=issue; nav.Update(in);
    REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Fault && nav.Status().find(issue)!=std::string::npos);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
  }
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in)); in.motion.dt=0.6; nav.Update(in);
  REQUIRE_ARENA(nav.Status().find("Control loop gap 600 ms")!=std::string::npos);
}
void RangeCorrectionsUseEachBeamHeadingAndMount() {
  const double degrees[]={0,90,-90,180};
  // Face-to-wall distances at true (500,700): both rear beams see the same
  // outer wall at cardinal headings; left/right IRs have a rearward offset too.
  const double ranges[][4]={{437,617,1437,617},{637,1417,1237,1417},
      {1237,417,637,417},{1437,1217,437,1217}};
  for (int row=0;row<4;++row) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    const double h=robot_geometry::Radians(degrees[row]);
    in.motion.pose={530,660,h}; in.motion.now=1;
    for (int sensor=0;sensor<4;++sensor) { in.valid[sensor]=true; in.rangeMM[sensor]=ranges[row][sensor]; }
    REQUIRE_ARENA(nav.StartGoal({800,1100,h},in));
    for (int sample=0;sample<3;++sample) {
      in.motion.now+=0.1;
      for (auto& stamp:in.stamp) stamp=in.motion.now;
      nav.ObserveDrivingPose(in);
    }
    REQUIRE_ARENA(Near(nav.ControlPose().x_MM,525) && Near(nav.ControlPose().y_MM,665));
    REQUIRE_ARENA(nav.PositionCorrection().x==0 && nav.PositionCorrection().y==0);
  }
  // Outside the finite horizontal wall span, its infinite Y plane must never be used.
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  in.motion.pose={500,900,-robot_geometry::PI/2};
  for (auto& valid:in.valid) valid=false;
  in.valid[0]=true; in.rangeMM[0]=237;
  REQUIRE_ARENA(nav.StartGoal({500,1700,-robot_geometry::PI/2},in));
  for (int sample=0;sample<4;++sample) {
    in.motion.now+=0.05; in.stamp[0]=in.motion.now; nav.ObserveDrivingPose(in);
  }
  REQUIRE_ARENA(Near(nav.ControlPose().y_MM,900));
}
// Fixed wall observations exercise the two lateral offsets at an oblique angle.
// No robot motion or dynamics are simulated, and yaw must remain gyro-derived.
void BothRearSonarsReferenceWithFullObliqueMounts() {
  const double heading=robot_geometry::Radians(30);
  for (int sensor:{1,3}) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    for (auto& valid:in.valid) valid=false;
    in.motion.pose={500,700,heading}; in.stoppedSince=in.motion.now;
    REQUIRE_ARENA(nav.BeginStoppedReference(in,-1,0));
    // True Y=720; rear faces are 83 mm back, and +/-86.4 mm left/right.
    // Project BOTH measured coordinates before converting a wall range to Y.
    const double lateral=sensor==1?86.4:-86.4;
    in.rangeMM[sensor]=(720-83*std::cos(heading)-lateral*std::sin(heading))/std::cos(heading);
    in.valid[sensor]=true;
    for (int packet=0;packet<60 && !nav.NeedsPositionCorrection();++packet) {
      in.motion.now+=0.02; in.stamp[sensor]=in.motion.now; nav.Update(in);
      REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
    }
    REQUIRE_ARENA(nav.NeedsPositionCorrection());
    REQUIRE_ARENA(nav.PositionCorrection().x==0 && Near(nav.PositionCorrection().y,20));
    REQUIRE_ARENA(in.motion.pose.headingRad==heading && in.motion.pose.x_MM==500 && in.motion.pose.y_MM==700);
  }
}
// Fixed sensor packets and neutral outputs; no robot dynamics are modeled.
void RearSonarYawReferenceIsBoundedAndOptional() {
  for (int scenario=0;scenario<5;++scenario) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    for (auto& valid:in.valid) valid=false;
    const double gyroHeading=robot_geometry::Radians(scenario==2?12:2);
    in.motion.pose={500,700,gyroHeading}; in.stoppedSince=in.motion.now;
    in.valid[1]=true; in.valid[3]=scenario!=1;
    in.rangeMM[1]=in.rangeMM[3]=617; // same south wall at actual heading zero
    in.stamp[1]=in.stamp[3]=in.motion.now;
    REQUIRE_ARENA(nav.BeginStoppedReference(in,-1,0));
    int rightSamples=0;
    for (int packet=0;packet<100 && !nav.NeedsPositionCorrection();++packet) {
      in.motion.now+=0.02;
      if (packet%5==0) {
        const int sensor=packet%10==0?1:3;
        in.stamp[sensor]=in.motion.now-(scenario==4 && sensor==3?localization_config::SONAR_READING_STALE_S+0.01:0);
        if (sensor==3 && scenario==3) in.rangeMM[3]=617+8*(++rightSamples%2);
      }
      nav.Update(in);
      REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
      REQUIRE_ARENA(in.motion.pose.headingRad==gyroHeading); // no raw-input mutation
    }
    REQUIRE_ARENA(nav.NeedsPositionCorrection());
    const double expected=scenario==0?navigation_detail::RearHeadingStep(-gyroHeading):0;
    REQUIRE_ARENA(Near(nav.HeadingCorrectionRad(),expected));
    REQUIRE_ARENA(nav.PositionCorrection().x==0); // wall tangential coordinate preserved
    REQUIRE_ARENA(Near(nav.ControlPose().headingRad,gyroHeading+expected));
    const auto xy=nav.PositionCorrection(); const double pendingHeading=nav.HeadingCorrectionRad();
    for (int packet=0;packet<3;++packet) {
      in.motion.now+=0.02; nav.Update(in);
      REQUIRE_ARENA(nav.HeadingCorrectionRad()==pendingHeading && nav.PositionCorrection().y==xy.y);
    }
    nav.ConfirmPositionCorrection();
    REQUIRE_ARENA(nav.HeadingCorrectionRad()==0);
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
  }
}
void HeadingReferenceCannotCreateEncoderMotion() {
  drive_kinematics::EncoderGyroOdometry odometry;
  const double counts[3]={100,200,300};
  const double rawYaw=37,delta=robot_geometry::Radians(2);
  odometry.Reset({500,700,robot_geometry::Radians(179)},counts,rawYaw);
  const double oldOffset=odometry.HeadingOffsetRad();
  odometry.CorrectHeading(delta);
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,robot_geometry::Radians(-179)));
  REQUIRE_ARENA(Near(robot_geometry::Wrap(odometry.HeadingOffsetRad()-oldOffset),delta));
  REQUIRE_ARENA(odometry.Update(counts,rawYaw,0,0.02));
  REQUIRE_ARENA(Near(odometry.Pose().x_MM,500) && Near(odometry.Pose().y_MM,700));
  REQUIRE_ARENA(Near(odometry.Pose().headingRad,robot_geometry::Radians(-179)));
  REQUIRE_ARENA(Near(odometry.ForwardSpeed(),0) && Near(odometry.LeftSpeed(),0));
}
// Stopped observations and explicit measured headings; no robot dynamics model.
void StorageRearWallReferenceIsFollowedByPhysicalAlignment() {
  for (bool havePair:{true,false}) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    for (auto& valid:in.valid) valid=false;
    in.motion.pose={500,700,0}; in.driveOutputsZero=true; in.stoppedSince=in.motion.now;
    const double physicalHeading=robot_geometry::Radians(3);
    for (int sensor:{1,3}) {
      const double lateral=sensor==1?86.4:-86.4;
      in.rangeMM[sensor]=(700-83*std::cos(physicalHeading)-lateral*std::sin(physicalHeading))/std::cos(physicalHeading);
      in.valid[sensor]=sensor==1 || havePair;
    }
    REQUIRE_ARENA(nav.StartGoal({500,700,0},in,{},-1,0,true,{},true));
    for (int packet=0;packet<100 && !nav.NeedsPositionCorrection();++packet) {
      in.motion.now+=0.02; in.stamp[1]=in.stamp[3]=in.motion.now; nav.Update(in);
    }
    REQUIRE_ARENA(nav.NeedsPositionCorrection() && nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
    const auto xy=nav.PositionCorrection();
    in.motion.pose.x_MM+=xy.x; in.motion.pose.y_MM+=xy.y;
    in.motion.pose.headingRad=robot_geometry::Wrap(in.motion.pose.headingRad+nav.HeadingCorrectionRad());
    nav.ConfirmPositionCorrection();
    if (!havePair) {
      REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete); // no sensor-driven block
      continue;
    }
    REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::AligningHeading);
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.Yaw()<0 && nav.Forward()==0 && nav.Left()==0);
    // Supply the measured aligned pose and a NEW matching pair, then reverify.
    in.motion.pose={500,700,0}; in.rangeMM[1]=in.rangeMM[3]=617;
    for (int packet=0;packet<100 && nav.GetState()!=GoalNavigationRoutine::State::Complete;++packet) {
      in.motion.now+=0.02; in.stamp[1]=in.stamp[3]=in.motion.now; nav.Update(in);
      if (nav.NeedsPositionCorrection()) {
        const auto correction=nav.PositionCorrection();
        in.motion.pose.x_MM+=correction.x; in.motion.pose.y_MM+=correction.y;
        in.motion.pose.headingRad=robot_geometry::Wrap(in.motion.pose.headingRad+nav.HeadingCorrectionRad());
        nav.ConfirmPositionCorrection();
      }
    }
    REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
  }
}
void UnusableAndCloseRangesNeverVetoMotion() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.StartGoal({750,950,0},in));
  nav.Update(in); REQUIRE_ARENA(nav.IsRunning() && std::hypot(nav.Forward(),nav.Left())>0);
  // A close REAR echo must not veto moving forward away from that obstacle.
  in.motion.now+=0.02; in.valid[3]=true; in.rangeMM[3]=25; in.stamp[3]=in.motion.now;
  nav.Update(in);
  REQUIRE_ARENA(nav.IsRunning() && nav.Forward()>0 && nav.Left()<0);
  REQUIRE_ARENA(nav.PositionCorrection().x==0 && nav.PositionCorrection().y==0);
}
void StoppedGoalCorrectionRequiresFreshStationaryRange() {
  for (bool keepValid:{true,false}) {
    GoalNavigationRoutine nav; auto in=MvpReference(nav);
    for (auto& valid:in.valid) valid=false;
    in.motion.pose={500,700,0}; REQUIRE_ARENA(nav.StartGoal({500,700,0},in,{},0,0));
    double applied=0;
    for (int tick=0;tick<60 && nav.GetState()!=GoalNavigationRoutine::State::Complete;++tick) {
      in.motion.now+=0.02; in.motion.pose={500,700,0};
      in.valid[0]=keepValid || tick<3; in.rangeMM[0]=445; in.stamp[0]=in.motion.now; nav.Update(in);
      if (nav.NeedsPositionCorrection()) {
        applied=nav.PositionCorrection().x;
        REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
        REQUIRE_ARENA(nav.PositionCorrection().y==0);
        in.motion.pose.x_MM+=applied;
        nav.ConfirmPositionCorrection();
      } else if (nav.GetState()!=GoalNavigationRoutine::State::Complete)
        REQUIRE_ARENA(Near(nav.PositionCorrection().x,0) && Near(nav.PositionCorrection().y,0));
    }
    REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
    REQUIRE_ARENA(Near(applied,keepValid?8:0));
  }
}
void MvpCodeRouteInput() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (const RobotPose invalid:std::vector<RobotPose>{
      {-1,700,0},{250,2500,0},{250,700,std::numeric_limits<double>::quiet_NaN()}}) {
    REQUIRE_ARENA(!nav.StartGoal({250,950,0},in,{invalid}));
    REQUIRE_ARENA(!nav.IsRunning() && nav.Forward()==0);
  }
  std::vector<RobotPose> points={{250,700,0},{250,950,0}};
  REQUIRE_ARENA(nav.StartGoal({250,1200,0},in,points));
  REQUIRE_ARENA(nav.IntermediateCount()==2);
  points.clear(); REQUIRE_ARENA(nav.IntermediateCount()==2);
  REQUIRE_ARENA(!nav.StartGoal({500,500,1},in,{}));
  REQUIRE_ARENA(nav.IntermediateCount()==2 && nav.Goal().y_MM==1200);
  nav.Abort();
  REQUIRE_ARENA(nav.StartGoal({250,700,0},in));
  REQUIRE_ARENA(nav.IntermediateCount()==0);
  nav.Abort();
  REQUIRE_ARENA(nav.StartGoal({250,950,0},in,{{250,450,0},{250,700,0}}));
  nav.Update(in); REQUIRE_ARENA(nav.LegIndex()==1);
}
void StartUsesAvailableYWithoutWaitingForRearX() {
  GoalNavigationRoutine nav;
  NavigationInput in;
  in.driveOutputsZero=true; in.stoppedSince=1;
  in.motion={{1000,950,0},2,0.02,true,false,false,0};
  in.valid[0]=true; in.rangeMM[0]=237; in.stamp[0]=2; // north wall face Y=1200, left IR lateral offset 63
  in.valid[1]=false; // rear sonar has no echo yet
  PoseInitialization settings;
  settings.xMM=0; settings.yMM=1200; settings.setHeading=true; settings.headingDeg=-90;
  settings.useArea=true; settings.areaPose={1000,900,-robot_geometry::PI/2};
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::ReferenceReady);
  REQUIRE_ARENA(nav.RequestedPose().x_MM==1000 && Near(nav.RequestedPose().y_MM,900));
  REQUIRE_ARENA(Near(nav.RequestedPose().headingRad,-robot_geometry::PI/2));
  REQUIRE_ARENA(nav.InitializationStatus().find("X kept (rear-left sonar unavailable)")!=std::string::npos);
  in.motion.pose=nav.RequestedPose(); nav.ConfirmReference();
  REQUIRE_ARENA(nav.HasReference());
  REQUIRE_ARENA(nav.StartGoal({300,900,-robot_geometry::PI/2},in));
  // A later valid rear range assists driving without committing global odometry.
  in.valid[0]=false; in.valid[1]=true; in.rangeMM[1]=867;
  RobotPose control;
  for (int sample=0;sample<3;++sample) {
    in.motion.now+=0.1; in.stamp[1]=in.motion.now; control=nav.ObserveDrivingPose(in);
  }
  REQUIRE_ARENA(control.x_MM<in.motion.pose.x_MM && in.motion.pose.x_MM==1000);
  REQUIRE_ARENA(nav.PositionCorrection().x==0 && nav.PositionCorrection().y==0);
  nav.Abort();
  // If every range is invalid/stale, both coordinates are preserved and travel is still available.
  for (auto& valid:in.valid) valid=false;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.RequestedPose().x_MM==1000 && nav.RequestedPose().y_MM==900);
  nav.ConfirmReference(); REQUIRE_ARENA(nav.HasReference());
}
void KnownPlacementRejectsOldPoseAndWrongWallReturns() {
  GoalNavigationRoutine nav;
  NavigationInput in; in.driveOutputsZero=true; in.stoppedSince=0;
  in.motion={{300,400,0},2,0.02,true,false,false,0};
  PoseInitialization settings;
  settings.xMM=0; settings.yMM=1200; settings.headingDeg=-90; settings.setHeading=true;
  settings.useArea=settings.seedPosition=true; settings.areaPose={1000,900,-robot_geometry::PI/2};
  const auto initialize=[&] {
    REQUIRE_ARENA(nav.InitializePose(settings));
    for (int frame=0;frame<30 && !nav.HasReference();++frame) {
      in.motion.now+=0.05;
      for (int sensor=0;sensor<4;++sensor) if (in.valid[sensor]) in.stamp[sensor]=in.motion.now;
      nav.Update(in);
      if (nav.NeedsPoseReset()) { in.motion.pose=nav.RequestedPose(); nav.ConfirmReference(); }
    }
    REQUIRE_ARENA(nav.HasReference());
  };
  in.valid[0]=true; in.rangeMM[0]=237;
  initialize();
  REQUIRE_ARENA(in.motion.pose.x_MM==1000 && Near(in.motion.pose.y_MM,900));
  // Electrically valid returns from the wrong structure cannot change the placement.
  in.motion.pose={300,400,0}; in.valid[1]=true; in.rangeMM[1]=217; in.rangeMM[0]=400;
  initialize();
  REQUIRE_ARENA(in.motion.pose.x_MM==1000 && in.motion.pose.y_MM==900);
  // Explicit axis skip is retained, independently of the other axis/heading.
  in.motion.pose={300,400,0}; settings.xMM=-1; in.rangeMM[0]=237;
  initialize();
  REQUIRE_ARENA(in.motion.pose.x_MM==300 && Near(in.motion.pose.y_MM,900));
  // Ordinary references never seed the named area's coordinates.
  in.motion.pose={300,400,-robot_geometry::PI/2};
  for (auto& valid:in.valid) valid=false;
  settings.xMM=0; settings.seedPosition=false; settings.setHeading=false;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(nav.RequestedPose().x_MM==300 && nav.RequestedPose().y_MM==400);
  nav.ConfirmReference();
  settings.seedPosition=true; in.driveOutputsZero=false;
  REQUIRE_ARENA(nav.InitializePose(settings)); nav.Update(in);
  REQUIRE_ARENA(!nav.NeedsPoseReset());
}
void YawDirectionCheckAllowsDelayedReversalButRejectsSustainedOpposition() {
  HeadingMotionControl feedback;
  // A newly requested CCW correction may initially brake a CW turn. The
  // previous monitor failed after 5 degrees even before the motors reversed.
  for (int tick=0;tick<15;++tick)
    REQUIRE_ARENA(feedback.CheckFeedback(0.2,robot_geometry::Radians(-40),0.02).empty());
  for (int tick=0;tick<20;++tick)
    REQUIRE_ARENA(feedback.CheckFeedback(0.2,robot_geometry::Radians(20),0.02).empty());
  // Every reversal establishes its own settling interval, not only startup.
  for (int tick=0;tick<15;++tick)
    REQUIRE_ARENA(feedback.CheckFeedback(-0.2,robot_geometry::Radians(40),0.02).empty());
  for (int tick=0;tick<20;++tick)
    REQUIRE_ARENA(feedback.CheckFeedback(-0.2,robot_geometry::Radians(-20),0.02).empty());
  feedback.Reset();
  int faultTick=-1;
  for (int tick=0;tick<40;++tick) {
    const auto fault=feedback.CheckFeedback(0.2,robot_geometry::Radians(-20),0.02);
    if (!fault.empty()) { faultTick=tick; REQUIRE_ARENA(fault.find("commanded CCW")!=std::string::npos); break; }
  }
  REQUIRE_ARENA(faultTick>=27 && faultTick<=30); // 300 ms response + five degrees opposite travel
  REQUIRE_ARENA(Near(feedback.FeedbackRequest(),0.2));
  REQUIRE_ARENA(Near(feedback.FeedbackMeasured(),robot_geometry::Radians(-20)));
  feedback.CheckFeedback(0,0,0.02);
  for (int tick=0;tick<15;++tick)
    REQUIRE_ARENA(feedback.CheckFeedback(0.2,robot_geometry::Radians(-40),0.02).empty());
}
void GoalStopUsesMeasuredPositionRatherThanPrediction() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  in.motion.pose={500,670,0}; in.forwardMMps=200; in.driveOutputsZero=false; in.stoppedSince=-1;
  REQUIRE_ARENA(nav.StartGoal({500,700,0},in)); nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Driving && nav.Forward()>0);
  in.motion.pose.y_MM=706; in.forwardMMps=0; in.driveOutputsZero=true; in.stoppedSince=in.motion.now;
  for (int frame=0;frame<40 && nav.GetState()!=GoalNavigationRoutine::State::Complete;++frame) {
    in.motion.now+=0.02; nav.Update(in);
    if (nav.NeedsPositionCorrection()) nav.ConfirmPositionCorrection();
  }
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
}
void ObliqueStoppedReferenceIsNormalOnlyAndNeverRestarts() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  const double heading=robot_geometry::Radians(30);
  in.motion.pose={500,700,heading}; in.driveOutputsZero=true; in.stoppedSince=in.motion.now;
  REQUIRE_ARENA(nav.BeginStoppedReference(in,0,-1));
  in.valid[0]=true;
  // Left ray is 30 deg oblique to the west-wall normal. True X is 520;
  // Include both the 63 mm lateral and 113 mm rearward mount offsets; Y remains unobservable.
  in.rangeMM[0]=520/std::cos(heading)+localization_config::IR_REARWARD_MM*std::tan(heading)-localization_config::IR_LATERAL_MM;
  for (int sample=0;sample<60 && !nav.NeedsPositionCorrection();++sample) {
    in.motion.now+=0.02; in.stamp[0]=in.motion.now; nav.Update(in);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
  }
  REQUIRE_ARENA(nav.NeedsPositionCorrection());
  const auto delta=nav.PositionCorrection();
  REQUIRE_ARENA(Near(delta.x,20) && delta.y==0 && Near(nav.ControlPose().headingRad,heading));
  REQUIRE_ARENA(!nav.StartGoal({800,700,heading},in)); // producer has not committed yet
  in.motion.now+=0.02; in.rangeMM[0]+=50; in.stamp[0]=in.motion.now; nav.Update(in);
  REQUIRE_ARENA(Near(nav.PositionCorrection().x,20)); // pending snapshot cannot change
  in.motion.pose.x_MM+=delta.x; nav.ConfirmPositionCorrection();
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete && !nav.NeedsPositionCorrection());
  in.motion.now+=0.02; nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
  REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0 && nav.PositionCorrection().x==0);
  REQUIRE_ARENA(in.motion.pose.y_MM==700 && in.motion.pose.headingRad==heading);
}
// Fixed input packets test controller decisions, without a robot dynamics model.
// Fixed encoder/IMU/Cobra packets check decisions; no robot dynamics model.
// Fixed sensor/encoder packets; no robot motion model.
void ContinuousTapeRechecksAfterEveryCorrection() {
  TapeSearchController scan;
  MotionInput motion={{500,1760,-robot_geometry::PI/2},0,0.02,true,false,false,0};
  scan.Start(motion.pose,motion.now);
  LineReading line; line.communicationValid=true;
  for (int i=0;i<4;++i) line.volts[i]=cobra_config::COBRA_FLOOR_V[i];
  motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,false);
  REQUIRE_ARENA(scan.GetState()==TapeSearchController::State::Approaching && scan.Left()<0);
  const auto minimum=motor_output::TapeTranslation(-1,1,0);
  REQUIRE_ARENA(minimum.valid && Near(scan.Left(),minimum.leftMMps));
  // An arbitrary encoder displacement must not insert a short-step stop.
  motion.pose.y_MM-=20;
  motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,false);
  REQUIRE_ARENA(scan.GetState()==TapeSearchController::State::Approaching && scan.Left()<0);
  for (auto& v:line.volts) v=position_driver_config::CENTER_DETECT_MIN_V;
  motion.pose.headingRad+=robot_geometry::Radians(5);
  motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,false);
  REQUIRE_ARENA(scan.GetState()==TapeSearchController::State::Approaching && !scan.Found() && scan.Yaw()<0);
  REQUIRE_ARENA(std::fabs(scan.Yaw())<=robot_geometry::Radians(position_driver_config::SCAN_YAW_ACCEL_DPS2)*motion.dt+1e-9);
  motion.pose.headingRad=-robot_geometry::PI/2;
  motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,false);
  REQUIRE_ARENA(scan.GetState()==TapeSearchController::State::Settling && scan.Left()==0 && scan.Yaw()==0);
  // A subsequent position/rotation correction that loses the pattern must recover.
  line.volts[2]=cobra_config::COBRA_FLOOR_V[2]; line.volts[3]=cobra_config::COBRA_FLOOR_V[3];
  motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,true);
  REQUIRE_ARENA(scan.GetState()==TapeSearchController::State::Approaching && scan.Left()>0 && !scan.Found());
  for (auto& v:line.volts) v=position_driver_config::CENTER_DETECT_MIN_V;
  for (int packet=0;packet<50 && scan.Running();++packet) {
    motion.now+=motion.dt; scan.Update(motion,line,true,motion.now,true);
  }
  REQUIRE_ARENA(scan.Found() && !scan.Fault() && scan.Left()==0 && scan.Yaw()==0);
  scan.Start(motion.pose,motion.now);
  motion.now+=motion.dt; scan.Update(motion,line,false,motion.now,false);
  REQUIRE_ARENA(scan.Running() && !scan.Found() && scan.Left()==0 && scan.Yaw()==0);
}
void CriticalHeadingRequiresActualSettledTolerance() {
  GoalNavigationRoutine nav; auto in=MvpReference(nav);
  for (auto& valid:in.valid) valid=false;
  const double target=-robot_geometry::PI/2;
  in.motion.pose={400,700,target+0.5*heading_control_config::HEADING_TOLERANCE_RAD};
  REQUIRE_ARENA(nav.StartGoal({400,700,target},in,{},-1,-1,true));
  nav.Update(in);
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::SettlingHeading);
  // A transient crossing of tolerance is not an aligned, stopped arrival.
  in.motion.pose.headingRad=target+robot_geometry::Radians(3);
  for (int packet=0;packet<30 && nav.GetState()!=GoalNavigationRoutine::State::AligningHeading;++packet) {
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && !nav.NeedsPositionCorrection());
  }
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::AligningHeading);
  in.motion.now+=0.02; nav.Update(in);
  REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()<0);
  REQUIRE_ARENA(!nav.NeedsPoseReset() && !nav.NeedsHeadingReset());
  REQUIRE_ARENA(Near(in.motion.pose.headingRad,target+robot_geometry::Radians(3)));
  // Supply an actual settled heading, without resetting or faking the gyro.
  in.motion.pose.headingRad=target;
  for (int packet=0;packet<80 && nav.GetState()!=GoalNavigationRoutine::State::Complete;++packet) {
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0);
    if (nav.NeedsPositionCorrection()) nav.ConfirmPositionCorrection();
  }
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
  // Next-task alignment is independent of the completed route/reference.
  in.motion.pose.headingRad=target+robot_geometry::Radians(4);
  REQUIRE_ARENA(nav.StartHeadingAlignment(target,in));
  for (int packet=0;packet<30 && nav.GetState()!=GoalNavigationRoutine::State::AligningHeading;++packet) {
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.GetState()!=GoalNavigationRoutine::State::Complete && !nav.NeedsPositionCorrection());
  }
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::AligningHeading);
  in.motion.pose.headingRad=target;
  for (int packet=0;packet<40 && nav.GetState()!=GoalNavigationRoutine::State::Complete;++packet) {
    in.motion.now+=0.02; nav.Update(in);
    REQUIRE_ARENA(nav.Forward()==0 && nav.Left()==0 && nav.Yaw()==0 && !nav.NeedsPositionCorrection());
  }
  REQUIRE_ARENA(nav.GetState()==GoalNavigationRoutine::State::Complete);
}
void TapePreparationHeadingIgnoresSonarAndIr() {
  GoalNavigationRoutine withRanges;
  auto ranges=MvpReference(withRanges);
  const double target=-robot_geometry::PI/2;
  ranges.motion.pose={500,900,target+robot_geometry::Radians(4)};
  REQUIRE_ARENA(withRanges.StartHeadingAlignment(target,ranges,
      robot_geometry::Radians(position_driver_config::SCAN_MAX_YAW_RATE_DPS),
      robot_geometry::Radians(position_driver_config::SCAN_YAW_ACCEL_DPS2)));
  auto withoutRanges=withRanges;
  const auto wallStatus=withRanges.WallSupportStatus();
  // Identical encoder/gyro packets; only sonar/IR validity and ranges differ.
  // There is no robot dynamics model or physical motion simulation here.
  for (int packet=0;packet<40;++packet) {
    ranges.motion.now+=ranges.motion.dt;
    for (int i=0;i<4;++i) {
      ranges.valid[i]=true; ranges.stamp[i]=ranges.motion.now;
      ranges.rangeMM[i]=(packet%2)?20:localization_config::SONAR_MAX_RANGE_MM;
    }
    auto absent=ranges; for (auto& valid:absent.valid) valid=false;
    withRanges.Update(ranges); withoutRanges.Update(absent);
    REQUIRE_ARENA(withRanges.GetState()==withoutRanges.GetState() &&
        Near(withRanges.Yaw(),withoutRanges.Yaw()) && withRanges.Forward()==0 && withRanges.Left()==0);
    REQUIRE_ARENA(withRanges.WallSupportStatus()==wallStatus &&
        !withRanges.NeedsPositionCorrection() && !withRanges.NeedsPoseReset() &&
        withRanges.HeadingCorrectionRad()==0 && Near(withRanges.ControlPose().headingRad,ranges.motion.pose.headingRad));
    if (packet==20) ranges.motion.pose.headingRad=target;
  }
  REQUIRE_ARENA(withRanges.GetState()==GoalNavigationRoutine::State::Complete);
}
void BackwardRetreatUsesEncoderProjectionAndLatchesStop() {
  BackwardRetreatController retreat;
  MotionInput motion={{500,1760,-robot_geometry::PI/2},1,0.02,true,false,false,0};
  REQUIRE_ARENA(retreat.Start(motion.pose,motion.now));
  motion.now+=motion.dt; retreat.Update(motion,false);
  const auto minimum=motor_output::BackwardTranslation(1,0);
  REQUIRE_ARENA(retreat.Running() && Near(retreat.Forward(),minimum.forwardMMps) && retreat.Left()==0 && retreat.Yaw()==0);
  // Fixed odometry packets: large lateral displacement does not finish retreat.
  motion.pose.y_MM+=200;
  motion.now+=motion.dt; retreat.Update(motion,false);
  REQUIRE_ARENA(retreat.Running() && !retreat.Complete() && std::fabs(retreat.TravelMM())<1e-7 && retreat.Left()==0);
  motion.pose.x_MM-=100;
  motion.pose.headingRad+=robot_geometry::Radians(2);
  motion.now+=motion.dt; retreat.Update(motion,false);
  REQUIRE_ARENA(retreat.Forward()<0 && retreat.Left()==0 && retreat.Yaw()<=0 && Near(retreat.TravelMM(),100));
  motion.pose.x_MM-=51;
  motion.now+=motion.dt; retreat.Update(motion,false);
  REQUIRE_ARENA(retreat.Running() && retreat.Forward()==0 && retreat.Left()==0 && retreat.Yaw()==0);
  // Coasting/noise back below 150 mm cannot trigger a corrective forward move.
  motion.pose.x_MM+=5;
  for (int packet=0;packet<20 && retreat.Running();++packet) {
    motion.now+=motion.dt; retreat.Update(motion,true);
    REQUIRE_ARENA(retreat.Forward()==0 && retreat.Left()==0 && retreat.Yaw()==0);
  }
  REQUIRE_ARENA(retreat.Complete() && !retreat.Fault());
  retreat.Start(motion.pose,motion.now);
  motion.healthy=false; motion.now+=motion.dt; retreat.Update(motion,false);
  REQUIRE_ARENA(retreat.Fault() && retreat.Forward()==0 && retreat.Yaw()==0);
  motion.healthy=true; retreat.Start(motion.pose,motion.now);
  motion.stopRequested=true; motion.now+=motion.dt; retreat.Update(motion,false);
  REQUIRE_ARENA(!retreat.Running() && retreat.Forward()==0 && retreat.Yaw()==0);
}
void RunActiveChecks() {
  SharpAnalogConversionAndValidity(); YawRateUsesSensorSampleTime();
  FixedCobraReferencesNeedNoCalibration(); FixedCobraRejectsDisconnectedAndInvalidReadings();
  ClockwiseRawCountsMatchOdometryAndWheelMonitor(); EncoderGyroOdometryChecks(); TitanOutputFloorPolarityAndQuantization();
  YawDirectionCheckAllowsDelayedReversalButRejectsSustainedOpposition();
  MvpStartReferenceAndStop(); FlexibleInitializationChecks(); IntermediatePoseToleranceChecks(); ContinuousGoalPoseChecks(); MinimumYawAndStationaryCorrectionChecks();
  ContinuousTransitChecks(); TravelWallSupportChecks();
  BoundedLateSamplesKeepOdometryAndAutoDriveHealthy(); HealthFailuresIdentifyTheirActualSource();
  RangeCorrectionsUseEachBeamHeadingAndMount(); BothRearSonarsReferenceWithFullObliqueMounts(); UnusableAndCloseRangesNeverVetoMotion();
  RearSonarYawReferenceIsBoundedAndOptional(); HeadingReferenceCannotCreateEncoderMotion();
  ClearancePassRequiresItsHeadingTolerance(); StorageRearWallReferenceIsFollowedByPhysicalAlignment();
  StoppedGoalCorrectionRequiresFreshStationaryRange(); MvpCodeRouteInput(); StartUsesAvailableYWithoutWaitingForRearX();
  KnownPlacementRejectsOldPoseAndWrongWallReturns(); GoalStopUsesMeasuredPositionRatherThanPrediction();
  ObliqueStoppedReferenceIsNormalOnlyAndNeverRestarts();
  ContinuousTapeRechecksAfterEveryCorrection();
  TapePreparationHeadingIgnoresSonarAndIr();
  BackwardRetreatUsesEncoderProjectionAndLatchesStop();
  CriticalHeadingRequiresActualSettledTolerance();
}
}
#ifdef ARENA_TEST_STANDALONE
int main() {
  try { RunActiveChecks(); std::cout<<"PASS: component checks for sensor-supported navigation, valid measurements, late samples, motor output and Teleop isolation\n"; }
  catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
#else
TEST(Project8, ActiveMotionAndSensing) { EXPECT_NO_THROW(RunActiveChecks()); }
#endif

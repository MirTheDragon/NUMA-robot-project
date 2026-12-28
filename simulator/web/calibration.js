// How far each servo really turns between its shortest and longest pulse, in degrees.
//
// The robot code only sends pulse widths. It assumes each servo turns a certain angle over its
// pulse range (the third number in RobotController.cpp's ServoConfig lines), and it cannot check.
// If a joint moves differently on the real robot, measure it and correct it here. The simulated
// joint then moves as the real one does, and the robot code stays as it is.
//
// The key is the end of the servo's name in the code. null means: believe the code.
export const REAL_TRAVEL = {
  Face_Pan: 60,         // on the robot: side to side is about a 60 degree window, where the code assumes 180
  Face_Tilt: null,      // code says 180, not checked
  HipHorizontal: null,  // code says 270, not checked
  HipVertical: null,    // code says 180, not checked
  Knee: null,           // code says 270, not checked
};

/** Servo angle at which the screen looks straight ahead: the rest position in RobotController.cpp. */
export const FACE_STRAIGHT = 30;

#include "ekf_models.hpp"

#include "utilities.h"

#include <cmath>

/**

   TODO

   Fill in the value of the process covariance matrix. The rows/columns of C are

   in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ].

   \param[out] Q Covariance matrix of the system.

   \param state_in    The current state estimate

   \param v           The input linear velocity

   \param w           The input angular velocity

   \param dt          Delta time

*/
//process covariance  
//How uncertain our motion model is
void sys_evaluate_WMWt( double WMWt[6][6], const State& state, double v, double w, double dt ){

  for( int r=0; r<6; r++ )

    for( int c=0; c<6; c++ )

      WMWt[r][c] = 0.0;

  // TODO

  // Fill in WMWt
  //inear and angular displacement
  double delta_x = std::abs(v) * dt;
  double delta_w = std::abs(w) * dt;

  //standard deviation of each state variable
  double sigma_x = 0.05 * delta_x + 0.01 * dt;
  double sigma_y = 0.05 * delta_x + 0.01 * dt;
  double sigma_z = 0.10 * delta_x + 0.01 * dt;

  double sigma_r = 0.05 * delta_x + 0.01 * dt;
  double sigma_p = 0.05 * delta_x + 0.01 * dt;
  double sigma_yaw = 0.05 * delta_w + 0.02 * delta_x + 0.01 * dt;

  //the diagonal with the corresponding variances
  WMWt[State::POS_X][State::POS_X] = sigma_x * sigma_x;
  WMWt[State::POS_Y][State::POS_Y] = sigma_y * sigma_y;
  WMWt[State::POS_Z][State::POS_Z] = sigma_z * sigma_z;

  WMWt[State::ROT_R][State::ROT_R] = sigma_r * sigma_r;
  WMWt[State::ROT_P][State::ROT_P] = sigma_p * sigma_p;
  WMWt[State::ROT_Y][State::ROT_Y] = sigma_yaw * sigma_yaw;
}

/**

   TODO

   Fill in the value of the measurement covariance matrix. The rows/columns of C

   are in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ]

   \param[out] R Covariance matrix of the sensors.

   \param state_in    The current state estimate

*/
//measurement covariance 
//How uncertain our sensors are
void meas_evaluate_R( double R[6][6], const State& state ){

  for( int r=0; r<6; r++ )

    for( int c=0; c<6; c++ )

      R[r][c] = 0.0;

  // TODO fill in the matrix R
  // GPS measurement standard deviations
  double sigma_lat = 0.000001;
  double sigma_lon = 0.000001;
  double sigma_alt = 0.1;

  // IMU measurement standard deviations
  double sigma_r = 0.01;
  double sigma_p = 0.01;
  double sigma_yaw = 0.01;

  // GPS measurement variances
  R[0][0] = sigma_lat * sigma_lat;
  R[1][1] = sigma_lon * sigma_lon;
  R[2][2] = sigma_alt * sigma_alt;

  // IMU measurement variances
  R[3][3] = sigma_r * sigma_r;
  R[4][4] = sigma_p * sigma_p;
  R[5][5] = sigma_yaw * sigma_yaw;
}


/**

   TODO

   Evaluate the system function.

   Compute the process model.

   This function returns the prediction of the next state based on the 

   current state estimate and the commmand input (linear/angular velocities).

   \param state_in    The current state estimate

   \param v           The input linear velocity

   \param w           The input angular velocity

   \param dt          Delta time

*/

//3d process model like the rotation
//Where we predict the robot will be next
State sys_evaluate_f( const State& state_in, double v, double w, double dt ){

  State state_out;

  // TODO Given state_in and delta_x and delta_w increments determine the prior

  // estimate state_out
  double delta_x = v * dt;
  double delta_w = w * dt;

  // current orientation
  double r = state_in.x[State::ROT_R];
  double p = state_in.x[State::ROT_P];
  double y = state_in.x[State::ROT_Y];

  // Predict next position
  state_out.x[State::POS_X] = state_in.x[State::POS_X]
      + delta_x * std::cos(p) * std::cos(y);

  state_out.x[State::POS_Y] = state_in.x[State::POS_Y]
      + delta_x * (std::cos(r) * std::sin(y)
      + std::sin(r) * std::sin(p) * std::cos(y));

  state_out.x[State::POS_Z] = state_in.x[State::POS_Z]
      + delta_x * (std::sin(r) * std::sin(y)
      - std::cos(r) * std::sin(p) * std::cos(y));

  // Predict next orientation
  state_out.x[State::ROT_R] = r;
  state_out.x[State::ROT_P] = p;
  state_out.x[State::ROT_Y] = y + delta_w;

  return state_out;

}

/**

   TODO

   Evaluate the system Jacobian.

   This function evaluates the Jacobian of the system functions g (see 

   sys_evaluate_g). The entry G[i][j] represents ( d g_i / d s_j )

   \param[out] G      The 6x6 Jacobian of the function g

   \param state       The state of the robot

   \param v           The input linear velocity

   \param w           The input angular velocity

   \param dt          Delta time

*/
//calculate the jacobian for the motion model so the WMW^t was the second part of 
// the equation  p=ApA^t + WMW where in my notes m=q 
//so now we calculate the A which is the jacobian 
void sys_evaluate_A( double A[6][6], const State& state, double v, double w, double dt ){

  for( int r=0; r<6; r++ )

    for( int c=0; c<6; c++ )

      A[r][c] = 0.0;

  // TODO

  // Given state, v, w and dt. Compute the system Jacobian G
  double delta_x = v * dt;

  //current orientation
  double r = state.x[State::ROT_R];
  double p = state.x[State::ROT_P];
  double y = state.x[State::ROT_Y];

  // diagonal entries = one
  for (int i = 0; i < 6; i++)
    A[i][i] = 1.0;

  // Partial derivatives of the predicted X position
  A[State::POS_X][State::ROT_P] =
      -delta_x * std::sin(p) * std::cos(y);

  A[State::POS_X][State::ROT_Y] =
      -delta_x * std::cos(p) * std::sin(y);

  // Partial derivatives of the predicted Y position
  A[State::POS_Y][State::ROT_R] =
      delta_x * (-std::sin(r) * std::sin(y)
      + std::cos(r) * std::sin(p) * std::cos(y));

  A[State::POS_Y][State::ROT_P] =
      delta_x * std::sin(r) * std::cos(p) * std::cos(y);

  A[State::POS_Y][State::ROT_Y] =
      delta_x * (std::cos(r) * std::cos(y)
      - std::sin(r) * std::sin(p) * std::sin(y));

  // Partial derivatives of the predicted Z position
  A[State::POS_Z][State::ROT_R] =
      delta_x * (std::cos(r) * std::sin(y)
      + std::sin(r) * std::sin(p) * std::cos(y));

  A[State::POS_Z][State::ROT_P] =
      -delta_x * std::cos(r) * std::cos(p) * std::cos(y);

  A[State::POS_Z][State::ROT_Y] =
      delta_x * (std::sin(r) * std::cos(y)
      + std::cos(r) * std::sin(p) * std::sin(y));
}

/**

   TODO

   Evaluate the GPS observation function.

   This function returns the expected satellite fix given the state of the robot

   \param state The state estimate

   \return      A satellite navigation fix (only the latitute, longitude

                and altitude members are used)

*/
//correction stage -- post running vm is better 
sensor_msgs::msg::NavSatFix meas_evaluate_gps( const State& state ){

  sensor_msgs::msg::NavSatFix nsf;

  // TODO

  // Given prior estimate state, determine the expected GPS measurement nsf

  double x = state.x[State::POS_X];
  double y = state.x[State::POS_Y];
  double z = state.x[State::POS_Z];

  //Geo eference coordinates
  double lat0 = -42.986687;
  double lon0 = -23.202501;
  double alt0 = 18.123;

  //world  to radians
  double theta = -20.0 * std::acos(-1.0) / 180.0;

  //Geo conversion factors
  double k_lat = 0.000009002;
  double k_lon = 0.00001226;

 //world coordinates to East, North and Up
  double east = x * std::cos(theta) - y * std::sin(theta);
  double north = x * std::sin(theta) + y * std::cos(theta);
  double up = z;

  //the expected GPS measurement
  nsf.latitude = lat0 + k_lat * north;
  nsf.longitude = lon0 + k_lon * east;
  nsf.altitude = alt0 + up;


  return nsf;

}

/**

   TODO

   Evaluate the IMU observation function.

   This function computes the expected imu orientation given the state of the 

   robot.

   \param state_in The current state estimate

   \return         A inertial navigation unit measurement (only the orientation

                   member is used).

*/
//basically just retreiving the rpy form our state vector 
sensor_msgs::msg::RPY meas_evaluate_imu( const State& state ){

  sensor_msgs::msg::RPY rpy;

  // TODO

  // Given the prior estimate state, determine the expected RPY measurement rpy  
  // getting the expected IMU orientation
  rpy.roll = state.x[State::ROT_R];
  rpy.pitch = state.x[State::ROT_P];
  rpy.yaw = state.x[State::ROT_Y];
  return rpy;

}

/** 

    TODO

    Observation Jacobian of the GPS

    This function returns the 3x3 observation Jacobian of the GPS. Essentially,

    this is the Jacobian of your meas_evaluate_gps function.

    \param[out] Hgps The 3x3 GPS Jacobian.

    \param[in]  state The state of the robot

*/
//post running vm is better 
void meas_evaluate_Hgps( double Hgps[3][3], const State& state ){

  // TODO

  // Fill the 3x3 Jacobian matrix Hgps of the GPS observations
 // gps Jacobian = zero
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      Hgps[r][c] = 0.0;

  // world heading to radians
  double theta = -20.0 * std::acos(-1.0) / 180.0;

  // 
  double k_lat = 0.000009002;
  double k_lon = 0.00001226;

  //partial derivatives of latitude
  Hgps[0][0] = k_lat * std::sin(theta);
  Hgps[0][1] = k_lat * std::cos(theta);

  //partial derivatives of longitude
  Hgps[1][0] = k_lon * std::cos(theta);
  Hgps[1][1] = -k_lon * std::sin(theta);

  //partial derivatives of altitude
  Hgps[2][2] = 1.0;
}

/** 

    Observation Jacobian of the IMU

    This function returns the 3x3 observation Jacobian of the IMU. Essentially,

    this is the Jacobian of your meas_evaluate_imu function.

    \param[out] Himu The 3x3 IMU Jacobian.

    \param[in]  state The state of the robot

*/
// calculating the H from the kalman gain equation
void meas_evaluate_Himu( double Himu[3][3], const State& state ){

  // TODO

  // Fill the 3x3 Jacobian matrix Himu of the IMU observations
  //setting the IMU Jacobian to zero
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      Himu[r][c] = 0.0;

  //setting the diagonal entries to one
  for (int i = 0; i < 3; i++)
    Himu[i][i] = 1.0;
}

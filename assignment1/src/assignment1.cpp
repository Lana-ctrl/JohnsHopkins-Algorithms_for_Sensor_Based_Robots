#include "assignment1.hpp"
#include <math.h>

// Compute the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation
void ForwardKinematics( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){
  
  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;

  // TODO
  // 1- First we assign values in radians. Note: 0-5 is for 1-6 indexing

  // 2- We store the sin and cos in variables
  double s1 = sin(q1), c1 = cos(q1);
  double s2 = sin(q2), c2 = cos(q2);
  double s3 = sin(q3), c3 = cos(q3);
  double s4 = sin(q4), c4 = cos(q4);
  double s5 = sin(q5), c5 = cos(q5);
  double s6 = sin(q6), c6 = cos(q6);

  // 3- Storing trigonometric terms for parallel planar joints (q2, q3, q4) in variables
  // cos(q2 + q3) = (cosq2*cosq3 - sinq2*sinq3) and sin(q2 + q3) = (sinq2*cosq3 + cosq2*sinq3)
  double c23 = c2 * c3 - s2 * s3;
  double s23 = s2 * c3 + c2 * s3;

  // cos(q2 + q3 + q4) and sin(q2 + q3 + q4)
  double c234 = c23 * c4 - s23 * s4;
  double s234 = s23 * c4 + c23 * s4;

  //==================================================
  // ROW 0: E[0][0] to E[0][3] R+p
  // =================================================================
  E[0][0] = c1 * c234 * c5 * c6 - s1 * s5 * c6 - c1 * s234 * s6;

  E[0][1] = -c1 * c234 * c5 * s6 + s1 * s5 * s6 - c1 * s234 * c6;

  E[0][2] = c1 * c234 * s5 + s1 * c5;

  // upper arm length (a2 = -0.425), and forearm length (a3 = -0.3922)
  E[0][3] = 0.1333 * s1 + 0.0997 * (c1 * c234 * s5 + s1 * c5) - 0.425 * c1 * c2 - 0.3922 * c1 * c23;


  // ============================================
  // ROW 1: E[1][0] to E[1][3]
  // =========================================================================
  E[1][0] = s1 * c234 * c5 * c6 + c1 * s5 * c6 - s1 * s234 * s6;

  E[1][1] = -s1 * c234 * c5 * s6 - c1 * s5 * s6 - s1 * s234 * c6;

  E[1][2] = s1 * c234 * s5 - c1 * c5;

  E[1][3] = -0.1333 * c1 + 0.0997 * (s1 * c234 * s5 - c1 * c5) - 0.425 * s1 * c2 - 0.3922 * s1 * c23;


  // =========================================================================
  // ROW 2: E[2][0] to E[2][3] 
  // =========================================================================
  E[2][0] = -s234 * c5 * c6 - c234 * s6;

  E[2][1] = s234 * c5 * s6 - c234 * c6;

  E[2][2] = -s234 * s5;

  // Base height (d1 = 0.1625), upper arm projection (a2 = -0.425),
  // forearm projection (a3 = -0.3922), and wrist extension (d5 = 0.0997)
  E[2][3] = 0.1625 - 0.425 * s2 - 0.3922 * s23 - 0.0997 * s234 * s5;


  // =========================================================================
  // ROW 3: E[3][0] to E[3][3] (Homogeneous Coordinates Scaling Row)
  // =========================================================================
  E[3][0] = 0.0;
  E[3][1] = 0.0;
  E[3][2] = 0.0;
  E[3][3] = 1.0;
}

// Compute the inverse of the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation
void ForwardKinematicsInverse( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){

  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;

  // TODO
  // can we do the inverse of one by one thing? why cant we get a result and get that inverse? but functiin is void plus maybe future scalability ok
  // Calculate the Forward Kinematics matri
  double E_fk[4][4];
  ForwardKinematics(q1, q2, q3, q4, q5, q6, E_fk);

  // Transpose 3x3 Rotation Matrix block 
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      E[r][c] = E_fk[c][r]; // we flip row and column
    }
  }

  //px, py, pz
  double px = E_fk[0][3];
  double py = E_fk[1][3];
  double pz = E_fk[2][3];

  // -R^T * p
  E[0][3] = -(E[0][0] * px + E[0][1] * py + E[0][2] * pz);
  E[1][3] = -(E[1][0] * px + E[1][1] * py + E[1][2] * pz);
  E[2][3] = -(E[2][0] * px + E[2][1] * py + E[2][2] * pz);

  // Homogeneous bottom row
  E[3][0] = 0.0;
  E[3][1] = 0.0;
  E[3][2] = 0.0;
  E[3][3] = 1.0;
}

// Compute the Adjoint transformation inverse matrix
// input E: the rotation/translation between the base and the hand frame
//          (as computed by the forward kinematics)
// output Ad: the 6x6 adjoint transformation inverse matrix
void AdjointTransformationInverse( double E[4][4], double Ad[6][6] ){

  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      Ad[r][c] = 0.0;  

  // TODO
  // Extracting rotation matrix transpose R^T 
  // R_transpose[r][c] = E[c][r] for the top-left 3x3 block??
  double Rt[3][3];
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      Rt[r][c] = E[c][r];
    }
  }

  // px, py, pz]
  double px = E[0][3];
  double py = E[1][3];
  double pz = E[2][3];

  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      Ad[r][c] = Rt[r][c];
    }
  }

  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      Ad[r + 3][c + 3] = Rt[r][c];
    }
  }

  // Skew-symmetric matrix -[p] is:
  // [   0   pz  -py ]
  // [ -pz    0   px ]
  // [  py  -px    0 ]
  for (int c = 0; c < 3; c++) {
    Ad[3][c] = pz * Rt[1][c] - py * Rt[2][c];

    Ad[4][c] = -pz * Rt[0][c] + px * Rt[2][c];

    Ad[5][c] = py * Rt[0][c] - px * Rt[1][c];
  }
}

// Compute and return the Jacobian of the robot given the current joint positions
// input: the joints angles
// output: the 6x6 Jacobian
void Jacobian( double q1, double q2, double q3, double q4, double q5, double q6, double J[6][6] ){
  
  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      J[r][c] = 0.0;

  // TODO
  double d1 = 0.1625, a2 = -0.425, a3 = -0.3922;
  double d4 = 0.1333, d5 = 0.0997, d6 = 0.0996;

  // indivisually matrix ta3reef
  double E1[4][4] = {
    { cos(q1), -sin(q1), 0, 0 },
    { sin(q1),  cos(q1), 0, 0 },
    {       0,        0, 1, d1 },
    {       0,        0, 0, 1 }
  };

  double E2[4][4] = {
    { cos(q2), -sin(q2),  0, 0 },
    {       0,        0, -1, 0 },
    { sin(q2),  cos(q2),  0, 0 },
    {       0,        0,  0, 1 }
  };

  double E3[4][4] = {
    { cos(q3), -sin(q3), 0, a2 },
    { sin(q3),  cos(q3), 0,  0 },
    {       0,        0, 1,  0 },
    {       0,        0, 0,  1 }
  };

  double E4[4][4] = {
    { cos(q4), -sin(q4), 0, a3 },
    { sin(q4),  cos(q4), 0,  0 },
    {       0,        0, 1, d4 },
    {       0,        0, 0,  1 }
  };

  double E5[4][4] = {
    { cos(q5), -sin(q5),  0,  0 },
    {       0,        0, -1, d5 },
    { sin(q5),  cos(q5),  0,  0 },
    {       0,        0,  0,  1 }
  };

  double E6[4][4] = {
    {  cos(q6), -sin(q6), 0,  0 },
    {        0,        0, 1, d6 },
    { -sin(q6), -cos(q6), 0,  0 },
    {        0,        0, 0,  1 }
  };

  double* E_list[6] = { (double*)E1, (double*)E2, (double*)E3, (double*)E4, (double*)E5, (double*)E6 };

  // Cumulative transformation matrix T (starts as Identity)
  double T[4][4] = {
    {1, 0, 0, 0},
    {0, 1, 0, 0},
    {0, 0, 1, 0},
    {0, 0, 0, 1}
  };

  // Looping 6 joints for  each column of J
  for (int i = 0; i < 6; i++) {
    // Current rotation R and position p from cumulative T
    double px = T[0][3], py = T[1][3], pz= T[2][3];
    double w_x = T[0][2];
    double w_y = T[1][2];
    double w_z = T[2][2];

    double v_x = py * w_z - pz * w_y;
    double v_y = pz * w_x - px * w_z;
    double v_z = px * w_y - py * w_x;

    // column i 
    J[0][i] = v_x;
    J[1][i] = v_y;
    J[2][i] = v_z;
    J[3][i] = w_x;
    J[4][i] = w_y;
    J[5][i] = w_z;

    double T_next[4][4] = {0};
    double* Ei = E_list[i];

    for (int r = 0; r < 4; r++) {
      for (int c = 0; c < 4; c++) {
        for (int k = 0; k < 4; k++) {
          T_next[r][c] += T[r][k] * Ei[k * 4 + c];
        }
      }
    }

    // putting T_next back to T
    for (int r = 0; r < 4; r++) {
      for (int c = 0; c < 4; c++) {
        T[r][c] = T_next[r][c];
      }
    }
  }
}

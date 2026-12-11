#include <math.h>
#include <stdlib.h>
#include <iostream>

/**
   TODO
   Implement a sample motion odometry
   \input sample: The pose of a sample
                  sample[0] is the x coordinate
		  sample[1] is the y coordinate and
		  sample[2] is the angle.
   \output sample: The updated sample
   \input delta: The pose increment in world frame
                 delta[0] = x_t - x_(t-1)
                 delta[1] = y_t - y_(t-1)
                 delta[2] = theta_t - theta_(t-1)
   \input alpha1: robot error parameter
   \input alpha2: robot error parameter
   \input alpha3: robot error parameter
   \input alpha4: robot error parameter
*/

void odometry_model( double sample[3],
		     double delta[3],
		     double alpha1,
		     double alpha2,
		     double alpha3,
		     double alpha4 ){

  // TODO

  //translation and rotation
  double trans = sqrt(delta[0] * delta[0] +
                      delta[1] * delta[1]);

  double rot1 = 0.0;
  double rot2 = 0.0;

  // First rotation before translation
  if (trans >= 0.01)
    rot1 = atan2(delta[1], delta[0]) - sample[2];


  rot1 = atan2(sin(rot1), cos(rot1));

  rot2 = delta[2] - rot1;
  rot2 = atan2(sin(rot2), cos(rot2));

  //standard deviations of the motion errors
  double sigma_rot1 = sqrt(alpha1 * rot1 * rot1 +
                           alpha2 * trans * trans);

  double sigma_trans = sqrt(alpha3 * trans * trans +
                            alpha4 * rot1 * rot1 +
                            alpha4 * rot2 * rot2);

  double sigma_rot2 = sqrt(alpha1 * rot2 * rot2 +
                           alpha2 * trans * trans);

  // Sample motion with Gaussian noise
  double noisy_rot1 = rot1 - pf_ran_gaussian(sigma_rot1);
  double noisy_trans = trans - pf_ran_gaussian(sigma_trans);
  double noisy_rot2 = rot2 - pf_ran_gaussian(sigma_rot2);

  noisy_rot1 = atan2(sin(noisy_rot1), cos(noisy_rot1));
  noisy_rot2 = atan2(sin(noisy_rot2), cos(noisy_rot2));

  double theta = sample[2] + noisy_rot1;

  sample[0] += noisy_trans * cos(theta);
  sample[1] += noisy_trans * sin(theta);

  sample[2] += noisy_rot1 + noisy_rot2;
  sample[2] = atan2(sin(sample[2]), cos(sample[2]));
}

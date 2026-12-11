/**
  Correct range: p_hit
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input z_max: maximum sensor range
  \input: sigma_hit: sensor standart deviation
  \return phit
*/
double p_hit( double r, double rs, double z_max, double sigma_hit ){
  // TODO
  double phit=0.0;

  // if invalid measurements = ignore
  if (!isfinite(r) || r < 0.0 || r > z_max || sigma_hit <= 0.0)
    return phit;

  if (!isfinite(rs) || !isfinite(sigma_hit) || z_max <= 0.0)
    return phit;

  // measured - expected range
  double error = r - rs;

  // gaussian probability density
  double gaussian = exp(-(error * error) /
                        (2.0 * sigma_hit * sigma_hit))
                    / (sqrt(2.0 * M_PI) * sigma_hit);

  // Normalizing Gaussian 
  double normalization = 0.5 *
    (erf((z_max - rs) / (sqrt(2.0) * sigma_hit))
    - erf(-rs / (sqrt(2.0) * sigma_hit)));

  if (normalization > 0.0)
    phit = gaussian / normalization;

  return phit;
}

/**
  Unexpected object: p_short
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input lambda_short: exponential parameter
  \return p_short
*/
double p_short( double r, double rs, double z_max, double lambda_short ){
  // TODO
  double pshort=0.0;

  // A short measurement must be closer than the expected range
  if (!isfinite(r) || !isfinite(rs) ||
      !isfinite(lambda_short) || r < 0.0 ||
      r > rs || r > z_max || rs <= 0.0 ||
      lambda_short <= 0.0)
    return pshort;

  //normalizing the exponential distribution
  double normalization = -expm1(-lambda_short * rs);

  if (normalization > 0.0)
    pshort = lambda_short * exp(-lambda_short * r)
             / normalization;

  return pshort;
} 

/**
  Failure: p_max
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input z_max: maximum sensor range
  \return p_max
 */
double p_max( double r, double rs, double z_max ){
  // TODO
  double pmax=0.0;

  // The sensor reports its maximum range
  if (isfinite(r) && isfinite(z_max) &&
      z_max > 0.0 && r == z_max)
    pmax = 1.0;

  return pmax;
}  


/**
   Random measurement: p_rand
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input z_max: maximum sensor range
  \return p_rand
*/
double p_rand( double r, double rs, double z_max ){
  // TODO
  double prand=0;

  // Random measurements are uniformly distributed
  if (isfinite(r) && isfinite(z_max) &&
      z_max > 0.0 && r >= 0.0 && r < z_max)
    prand = 1.0 / z_max;

  return prand;
}

/**
   beam model
   Implement the beam model for a laser range finder. The function
   returns the probability P( z | s, m ), that is the probability that a 
   measurement z was caused by a robot in a state s and in a map m.
   \input Map* m:  The map of the environment the robot.
   \input Scan z: A vector of laser beams. Each beam has two members: range and 
                  bearing. You can access the range if the ith beam with
		  z[i].range and the bearing of the ith beam with z[i].bearing.
   \input State s: The state of the robot with respect to the world frame.
                   The x coordinate is given by s[0], the y coordinate by s[1]
		   and the angle theta by s[2].
   \input Pose laser_pose: The position and orientation of the laser with 
                           respect to the robot's coordinate frame. The x, y
			   and angle are given by coordinate is laser_pose[0]
			   laser_pose[1] and laser_pose[2] respectively.
   \input sigma_hit: The standard variation of errors of a beam
   \input lambda_short: The p_short exponential parameter
   \input z_max:  The laser maximum range (in meters)
   \input w_hit:  The coefficient of measurements
   \input w_short:The coefficient of measurements
   \input w_max:  The coefficient of measurements
   \input w_rand: The coefficient of random errors
   \return        The probability p( z | s, m )
*/

double beam_model( Map* map,
		   Scan& z,
		   State s, 
		   Pose laser_pose, 
		   double sigma_hit, 
		   double lambda_short,
		   double z_max, 
		   double w_hit,
		   double w_short,
		   double w_max,
		   double w_rand ){

  double p = 1.0;

  if (map == nullptr || z.empty() ||
      !isfinite(z_max) || z_max <= 0.0)
    return p;

 
  double laser_x = s[0] + cos(s[2]) * laser_pose[0]
                        - sin(s[2]) * laser_pose[1];

  double laser_y = s[1] + sin(s[2]) * laser_pose[0]
                        + cos(s[2]) * laser_pose[1];

  double laser_theta = s[2] + laser_pose[2];

  // 60 beams to reduce computation
  size_t step = (z.size() + 59) / 60;

  
  for (size_t i = 0; i < z.size(); i += step){

    double r = z[i].range;

    // if invalid laser measurements = ignore
    if (!isfinite(r) || r < 0.0 || r > z_max ||
        !isfinite(z[i].bearing))
      continue;

    // beam direction in w frame
    double bearing = laser_theta + z[i].bearing;

    // using map to find expected range
    double rs = map_calc_range(map, laser_x, laser_y,
                               bearing, z_max);

    if (!isfinite(rs) || rs < 0.0 || rs > z_max)
      continue;

    // here we combine the ofur probabillities 
    double probability =
        w_hit * p_hit(r, rs, z_max, sigma_hit)
      + w_short * p_short(r, rs, z_max, lambda_short)
      + w_max * p_max(r, rs, z_max)
      + w_rand * p_rand(r, rs, z_max);

    p += probability;
  }

  return p;
}

#include "assignment3_context.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <cmath>


ASBRContext::ASBRContext( const moveit::core::RobotModelConstPtr& robotmodel,
			  const std::string& name, 
			  const std::string& group ):
  planning_interface::PlanningContext( name, group ),
  robotmodel( robotmodel ){}

ASBRContext::~ASBRContext(){}

bool ASBRContext::state_collides( const vertex& q ) const {

  // create a robot state
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", q );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );
  
  if( getPlanningScene()->isStateColliding( robotstate, "manipulator", false ) )
    { return true; }
  else
    { return false; }
  
}

ASBRContext::vertex ASBRContext::interpolate( const ASBRContext::vertex& qA, 
					      const ASBRContext::vertex& qB, 
					      double t ){

  ASBRContext::vertex qt( qA.size(), 0.0 );
  for( std::size_t i=0; i<qt.size(); i++ )
    { qt[i] = ( 1.0 - t )*qA[i] + t*qB[i]; }
  return qt;

}

// TODO
ASBRContext::index ASBRContext::select_config_from_tree( const std::vector<ASBRContext::weight>& w ){
  ASBRContext::index i;

  // TODO
    i = 0;
    double total = 0.0; // the total of all weights.

    for (std::size_t j = 0; j < w.size(); j++) {
        total += w[j];
    }

    //random number between 0 and total.
    double r = ((double) rand() / (RAND_MAX + 1.0)) * total;

    // where is r 
    double cumulative = 0.0;
 
    for (std::size_t j = 0; j < w.size(); j++) {

        cumulative += w[j];

        if (r < cumulative) {
            i = j;
            break;
        }
    }

  return i;
}


// TODO
ASBRContext::vertex ASBRContext::sample_nearby( const ASBRContext::vertex& q ){
  ASBRContext::vertex q_rand;

  // TODO
    for (int attempt = 0; attempt < 100; attempt++) {
        q_rand.resize(q.size());

        // loop through each joint
        for (std::size_t j = 0; j < q.size(); j++) {

            // offset? for joint
            double offset = (((double) rand() / (RAND_MAX + 1.0)) * 0.4) - 0.2;

            // offset + joint position
            q_rand[j] = q[j] + offset;
        }

        // checking the sampled config collides
        if (!state_collides(q_rand)) {
            return q_rand;
        }
    }

    // sampling failed after 100 attempts -- Not sure!
    q_rand.clear();

  return q_rand;
}

// TODO
ASBRContext::index ASBRContext::find_nearest_configuration( const std::vector<ASBRContext::vertex>& V,
							    const ASBRContext::vertex& q ){
  // TODO
    int imin = 0;

    // Calculating squared distance from V[0] to q.
    double min_distance = 0.0;

    for (std::size_t j = 0; j < q.size(); j++) {
        double diff = V[0][j] - q[j];
        min_distance = min_distance + diff * diff;
    }

    //Comparing remaining configurations.
    for (std::size_t i = 1; i < V.size(); i++) {

        double distance = 0.0;

        for (std::size_t j = 0; j < q.size(); j++) {
            double diff = V[i][j] - q[j];
            distance += diff * diff;
        }

        //Updating nearest configuration.
        if (distance < min_distance) {
            min_distance = distance;
            imin = i;
        }
    }
  return imin;
}

// TODO
bool ASBRContext::is_local_path_collision_free( const ASBRContext::vertex& q,
						const ASBRContext::vertex& q_rand ){

  // TODO
  // not speciffied how many steps ?? following slides i guess
    //squared distance between the configs
    double distance_squared = 0.0;

    for (std::size_t j = 0; j < q.size(); j++) {
        double diff = q_rand[j] - q[j];
        distance_squared += diff * diff;
    }

    // calculate the distance
    double distance = std::sqrt(distance_squared);

    // checking approx every 0.05 radians in joint space
    int steps = static_cast<int>(std::ceil(distance / 0.05));

    if (steps < 1) {
        steps = 1;
    }

    for (int j = 0; j <= steps; j++) {

        //t between 0 and 1.
        double t = (double) j / steps;

        // robot config at t
        ASBRContext::vertex q_test = interpolate(q, q_rand, t);

        // does config collide?
        if (state_collides(q_test)) {
            return false;
        }
    }

  return true;
}


// TODO
ASBRContext::path ASBRContext::search_path( const std::vector<vertex>& V,
					    const std::vector<index> parent,
					    const index& idx_init,
					    const index& idx_goal ){
  ASBRContext::path P;
  // TODO
   // target config
    ASBRContext::index current = idx_goal;

    // revesre from goal to start
    while (current != idx_init) {

        // add config to path
        P.push_back(V[current]);

        // not sure 
        current = parent[current];
    }
    // the starting configuration added
    P.push_back(V[idx_init]);

    // Reversing path so it goes from start to goal
    ASBRContext::path reversed_P;
    for (int j = static_cast<int>(P.size()) - 1; j >= 0; j--) {
        reversed_P.push_back(P[j]);
    }

    P = reversed_P;
  return P;
}

// TODO
ASBRContext::path ASBRContext::est( const ASBRContext::vertex& q_init,
                                    const ASBRContext::vertex& q_goal ){
  ASBRContext::path P;

  // Create two trees, one rooted at the start and one at the goal.
  std::vector<vertex> V_start(1, q_init);
  std::vector<vertex> V_goal(1, q_goal);

  std::vector<index> parent_start(1, 0);
  std::vector<index> parent_goal(1, 0);

  // EST density weights and incremental neighbor counts.
  std::vector<weight> w_start(1, 1.0);
  std::vector<weight> w_goal(1, 1.0);
  std::vector<int> neighbor_count_start(1, 0);
  std::vector<int> neighbor_count_goal(1, 0);

  const int max_iterations = 10000;
  const double neighbor_radius = 0.5;
  const double neighbor_radius_squared = neighbor_radius * neighbor_radius;

  for (int iteration = 0; iteration < max_iterations; iteration++) {

    // An index is valid only when a new vertex was inserted this iteration.
    index new_start_index = 0;
    index new_goal_index = 0;
    bool added_start = false;
    bool added_goal = false;

    // Expand each tree once.
    for (int tree_number = 0; tree_number < 2; tree_number++) {
      const bool expand_start = (tree_number == 0);

      std::vector<vertex>& V = expand_start ? V_start : V_goal;
      std::vector<index>& parent = expand_start ? parent_start : parent_goal;
      std::vector<weight>& w = expand_start ? w_start : w_goal;
      std::vector<int>& neighbor_count =
          expand_start ? neighbor_count_start : neighbor_count_goal;

      index selected = select_config_from_tree(w);
      vertex q = V[selected];
      vertex q_rand = sample_nearby(q);

      if (q_rand.empty()) {
        continue;
      }

      // sample_nearby rejects colliding endpoints, and this checks the
      // entire local path (including both endpoints).
      if (!is_local_path_collision_free(q, q_rand)) {
        continue;
      }

      // Compare the new vertex with each existing vertex exactly once.
      const index new_index = V.size();
      int new_neighbor_count = 0;

      for (std::size_t i = 0; i < V.size(); i++) {
        double distance_squared = 0.0;
        for (std::size_t k = 0; k < q_rand.size(); k++) {
          double diff = V[i][k] - q_rand[k];
          distance_squared += diff * diff;
        }

        if (distance_squared < neighbor_radius_squared) {
          ++neighbor_count[i];
          ++new_neighbor_count;
          w[i] = 1.0 / (1.0 + neighbor_count[i]);
        }
      }

      V.push_back(q_rand);
      parent.push_back(selected);
      neighbor_count.push_back(new_neighbor_count);
      w.push_back(1.0 / (1.0 + new_neighbor_count));

      if (expand_start) {
        new_start_index = new_index;
        added_start = true;
      } else {
        new_goal_index = new_index;
        added_goal = true;
      }
    }

    // Only test connections involving newly added vertices. Testing both
    // directions matters because the opposite tree may have just grown.
    for (int direction = 0; direction < 2; direction++) {
      const bool from_start = (direction == 0);
      if (from_start ? !added_start : !added_goal) {
        continue;
      }

      const std::vector<vertex>& V = from_start ? V_start : V_goal;
      const std::vector<vertex>& V_other = from_start ? V_goal : V_start;
      const index new_index = from_start ? new_start_index : new_goal_index;
      const index nearest = find_nearest_configuration(V_other, V[new_index]);

      if (!is_local_path_collision_free(V[new_index], V_other[nearest])) {
        continue;
      }

      const index start_connection = from_start ? new_index : nearest;
      const index goal_connection = from_start ? nearest : new_index;

      path P_start = search_path(V_start, parent_start, 0, start_connection);
      path P_goal = search_path(V_goal, parent_goal, 0, goal_connection);

      // Start -> start connection -> goal connection -> goal.
      P = P_start;
      for (int j = static_cast<int>(P_goal.size()) - 1; j >= 0; j--) {
        P.push_back(P_goal[j]);
      }
      return P;
    }
  }

  // No path found within the iteration limit.
  return P;
}

void ASBRContext::solve( planning_interface::MotionPlanResponse &res ){

  // This is mainly for convenience.
  std::vector<double> qstart, qfinal;

  for( size_t i=0; i<6; i++ ){
    qfinal.push_back(request_.goal_constraints[0].joint_constraints[i].position);
    qstart.push_back(request_.start_state.joint_state.position[i]);
  }
  
  // start the timer
  rclcpp::Clock clock;
  rclcpp::Time t1 = clock.now();
  path P = est( qstart, qfinal );
  // end the timer
  rclcpp::Time t2 = clock.now();

  std::cout << "Your path has length " << P.size() << std::endl;

  // The rest is to fill in the animation.
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", qstart );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );

  res.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(robotmodel, "ur5e");
  for( std::size_t i=1; i<P.size(); i++ ){
    for( double t=0.0; t<=1.0; t+=0.01 ){
      vertex q = interpolate( P[i-1], P[i], t );
      robotstate.setJointGroupPositions( "ur5e", q );
      res.trajectory->addSuffixWayPoint( robotstate, 0.1 );
    }
  }

  //
  rclcpp::Duration planning_time = t2-t1;
  res.planning_time = planning_time.seconds();
  res.error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  
}

void ASBRContext::solve( planning_interface::MotionPlanDetailedResponse& )
{}

void ASBRContext::clear(){}

bool ASBRContext::terminate(){return true;}

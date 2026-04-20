#include "rm_planning/rm_planning_node.h"

int main(int argc, char** argv)
{
  ros::init(argc, argv, "rm_planning");
  ros::NodeHandle nh("~");
  rm_planning::PlanningNode planning_node(nh);

  double loop_rate_hz;
  nh.param("loop_rate", loop_rate_hz, 100.0);
  ros::Rate loop_rate(loop_rate_hz);
  while (ros::ok())
  {
    ros::spinOnce();
    planning_node.run();
    loop_rate.sleep();
  }
  return 0;
}

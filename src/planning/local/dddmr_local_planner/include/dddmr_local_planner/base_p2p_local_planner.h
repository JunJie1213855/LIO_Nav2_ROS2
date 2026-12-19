/*
* BSD 3-Clause License

* Copyright (c) 2024, DDDMobileRobot

* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:

* 1. Redistributions of source code must retain the above copyright notice, this
*    list of conditions and the following disclaimer.

* 2. Redistributions in binary form must reproduce the above copyright notice,
*    this list of conditions and the following disclaimer in the documentation
*    and/or other materials provided with the distribution.

* 3. Neither the name of the copyright holder nor the names of its
*    contributors may be used to endorse or promote products derived from
*    this software without specific prior written permission.

* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#ifndef DDDMR_LOCAL_PLANNER_BASE_P2P_LOCAL_PLANNER_H
#define DDDMR_LOCAL_PLANNER_BASE_P2P_LOCAL_PLANNER_H

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/buffer.h>

#include <dddmr_local_planner/dddmr_enum_states.h>
#include <memory>
#include <string>
#include <vector>


namespace dddmr_local_planner {

  /**
   * @class BaseLocalPlanner
   * @brief Provides an interface for local planners used in navigation. All local planners written as plugins for the navigation stack must adhere to this interface.
   */
  class BaseP2PLocalPlanner{

    public:
      /**
       * @brief  Given the current position, orientation, and velocity of the robot, compute velocity commands
       * @param cmd_vel Will be filled with the velocity command to be passed to the robot base
       * @return PlannerState based on the condition implemented
       */
      virtual PlannerState computeVelocityCommands(std::string traj_gen_name, geometry_msgs::msg::Twist& cmd_vel) = 0;
      
      /**
       * @brief  Check if the goal position has been achieved by the local planner
       * @return True if achieved, false otherwise
       */
      virtual bool isGoalReached() = 0;

      /**
       * @brief  Check the heading of the robot is pointing to the future plan
       * @return True if aligned, false otherwise
       */
      virtual bool isInitialHeadingAligned(double m_tolerance) = 0;

      /**
       * @brief  Check the shortest angle between goal and robot heading is aligned
       * @return True if aligned, false otherwise
       */
      virtual bool isGoalHeadingAligned() = 0;

      /**
       * @brief  Set the plan that the local planner is following
       * @param plan The plan to pass to the local planner
       * @return True if the plan was updated successfully, false otherwise
       */
      virtual bool setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan) = 0;

      virtual void initialize(std::string name, std::shared_ptr<tf2_ros::Buffer> tf2Buffer, dddmr_local_planner::PToPMoveBaseActionServer* as) = 0;

      virtual geometry_msgs::msg::TransformStamped getGlobalPose() = 0;

      /**
       * @brief  Virtual destructor for the interface
       */
      virtual ~BaseP2PLocalPlanner(){}

    protected:
      BaseP2PLocalPlanner(){}
  };
};  // namespace dddmr_local_planner

#endif  // dddmr_local_planner_BASE_P2P_LOCAL_PLANNER_H

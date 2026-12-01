#pragma once

#include "maze.hpp"

/*
@brief Initializes motor PWM and (when enabled) both encoder timers
@param none
@return true if the motion hardware initialized
*/
bool MazeMotion_Init();

/*
@brief Turns the mouse in place from current to requested heading
@param current Current heading
@param target Desired heading
@return true after the IMU confirms the turn
*/
bool MazeMotion_Turn(MazeDirection current, MazeDirection target);

/*
@brief Drives straight one maze cell using calibrated encoder counts
@param none
@return true if both encoders reached one cell before timeout
*/
bool MazeMotion_ForwardCell();

#pragma once

// Calibrate these from the actual ambient-subtracted IR readings.
// Zero means "not calibrated"; the navigation task will not drive.
#define MAZE_IR_LEFT_THRESHOLD         0u
#define MAZE_IR_RIGHT_THRESHOLD        0u
#define MAZE_IR_FRONT_LEFT_THRESHOLD   0u
#define MAZE_IR_FRONT_RIGHT_THRESHOLD  0u

// Keep disabled until the thresholds, wheel encoders, and yaw axes are checked.
#define MAZE_ENABLE_MOTION 0

// These values MUST be calibrated on the assembled mouse before enabling motion.
#define MAZE_ENCODER_TICKS_PER_CELL 0u
#define MAZE_FORWARD_PWM            180u
#define MAZE_TURN_PWM               150u
#define MAZE_FORWARD_TIMEOUT_MS     3000u
#define MAZE_TURN_TIMEOUT_MS        2500u

// If your hardware maps TIM3/TIM4 to the opposite wheels, the distance
// check still works as long as each counter increases/decreases when rolling.

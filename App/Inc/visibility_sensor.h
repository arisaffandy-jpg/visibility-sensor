#ifndef VISIBILITY_SENSOR_H
#define VISIBILITY_SENSOR_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

void VisibilitySensor_Init(void);
void VisibilitySensor_Task(void);
void VisibilitySensor_RunOnce(void);
void VisibilitySensor_HandleCommand(const char *command);

#endif

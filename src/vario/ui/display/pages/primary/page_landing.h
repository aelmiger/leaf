#pragma once

#include <Arduino.h>

#include "ui/input/buttons.h"

void landingPage_draw(void);
void landingPage_button(Button button, ButtonEvent state, uint8_t count);

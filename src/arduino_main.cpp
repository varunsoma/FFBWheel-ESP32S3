/* Arduino entry point: the framework calls setup() once and loop() forever.
   All application logic lives in the C modules (see app.h / main.c).        */
#include <Arduino.h>
#include "app.h"

void setup() { App_Init(); }
void loop()  { App_Loop(); }

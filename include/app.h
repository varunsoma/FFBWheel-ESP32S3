#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Called once from setup() (arduino_main.cpp) */
void App_Init(void);
/* Called repeatedly from loop() */
void App_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */

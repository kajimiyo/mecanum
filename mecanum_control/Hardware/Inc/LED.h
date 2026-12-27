//
//

#ifndef LED_H
#define LED_H

#include <stdint.h>

/* Call after TIM17 is initialized. The LED starts off. */
void LED_Init(void);

/* Set brightness from 0 (off) to 100 (full). Higher values are clamped. */
void LED_On(uint8_t light_level);
void LED_Off(void);

/* Switch off or restore the last nonzero brightness set by LED_On(). */
void LED_Toggle(void);

/* Call periodically to update the two-second breathing cycle. */
void LED_breath(void);

#endif /* LED_H */

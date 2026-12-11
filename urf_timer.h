#include <stdint.h>

void time_start();
void time_pause();
void time_resume();
void time_stop();
void time_adjust(int ms_shift);
uint32_t micros();
uint32_t micros_count(); //based on time interrupt, default step 250 us
uint32_t millis();
uint32_t seconds();
void delay_ms(uint32_t ms);
void delay_mcs(uint32_t mcs);
void schedule_event(uint32_t steps_dt, void (*tm_event)(void), int repeated);
void schedule_subevent1(uint32_t steps_dt, void (*tm_event)(void));
void schedule_subevent2(uint32_t steps_dt, void (*tm_event)(void));
//void schedule_subevent(uint32_t steps_dt, void (*tm_event)(void));
void schedule_event_delayed(uint32_t delay, uint32_t steps_dt, void (*tm_event)(void), int repeated);
void schedule_event_adjust(int dt);
//Moves the pending COMPARE[0] of the running schedule by dt steps, for this period only.
//Returns 0 (and changes nothing) if the new compare time would be less than 50 us away.
int schedule_event_shift(int dt);
uint32_t schedule_event_remaining_us(void);
void schedule_event_stop();
void schedule_event_cancel_sub1();
void schedule_event_cancel_sub2();

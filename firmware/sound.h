#ifndef SOUND_H_
#define SOUND_H_

typedef enum {
    SOUND_START,
    SOUND_BUMP,
    SOUND_BOUNDARY,
    SOUND_HOLE,
    SOUND_PARKED
} sound_event_t;

void sound_init(void);
void sound_play(sound_event_t event);

#endif

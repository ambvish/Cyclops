#include "sound.h"
#include "open_interface.h"

// all sounds play from song slot 0 (slot 0 works on every bot)
#define SLOT 0
static unsigned char start_notes[] = {60, 72, 84, 96};
static unsigned char start_duration[] = {32, 32, 32, 32};
static unsigned char bump_notes[] = {79, 88};
static unsigned char bump_duration[] = {8, 12};
static unsigned char boundary_notes[] = {72, 72, 72};
static unsigned char boundary_duration[] = {6, 6, 12};
static unsigned char hole_notes[] = {60, 53, 45};
static unsigned char hole_duration[] = {8, 8, 20};
static unsigned char parked_notes[] = {79, 88};
static unsigned char parked_duration[] = {32, 32};

static void load(sound_event_t event) {
    switch (event) {
    case SOUND_START:
        oi_loadSong(SLOT, 4, start_notes, start_duration);
        break;
    case SOUND_BUMP:
        oi_loadSong(SLOT, 2, bump_notes, bump_duration);
        break;
    case SOUND_BOUNDARY:
        oi_loadSong(SLOT, 3, boundary_notes, boundary_duration);
        break;
    case SOUND_HOLE:
        oi_loadSong(SLOT, 3, hole_notes, hole_duration);
        break;
    case SOUND_PARKED:
        oi_loadSong(SLOT, 2, parked_notes, parked_duration);
        break;
    }
}

void sound_init(void) {
    load(SOUND_START);
}

// load the song into slot 0 right before playing it
void sound_play(sound_event_t event) {
    load(event);
    oi_play_song(SLOT);
}

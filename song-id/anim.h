// Idle animation for the cover area while no album cover is showing.
#pragma once
#include <stdint.h>

typedef enum {
    ANIM_IDLE,       // waiting for music: slow plasma
    ANIM_LISTEN,     // recording: faster, with ripples that pulse with the music
    ANIM_IDENTIFY,   // talking to AudD / fetching art: a scan line sweeps down
} anim_mode_t;

// Draw one frame for time t_ms. loudness 0..1 drives the ripples in
// ANIM_LISTEN. Takes ~40-50 ms of CPU at 126 MHz.
void anim_frame(uint32_t t_ms, anim_mode_t mode, float loudness);

#pragma once

#include <stdint.h>
#include <stdlib.h>

#include "AP_Notify_config.h"

class MMLPlayer {
public:
    void update();
    void play(const char* string);
    void stop();

#if AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED
    // true if a tune is playing and it repeats ("MB")
    bool repeating() const { return _playing && _ends_repeating; }

    // play tunes without sound, so that they can still be sent to the
    // GCS when there is no working buzzer
    void set_silent(bool silent) { _silent = silent; }
#endif  // AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED

private:

    // true if tunes are played without sound
    bool silent() const {
#if AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED
        return _silent;
#else
        return false;
#endif  // AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED
    }

    // initialise ready to play string
    void prepare_to_play_string(const char* string);

    bool _playing;

    uint32_t _note_duration_us;
    uint32_t _note_start_us;
    const char* _string;
    uint8_t _tempo;
    uint16_t _default_note_length;
    uint8_t _volume;
    size_t _next;
    uint8_t _octave;
    float _silence_duration;
    bool _repeat;
#if AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED
    bool _ends_repeating;  // the tune being played repeats
    bool _silent;

    // true if a string repeats once played
    static bool ends_repeating(const char* string);
    // as next_char(), next_number() and next_dots(), reading string
    // from position next
    static char scan_char(const char *string, size_t &next);
    static uint16_t scan_number(const char *string, size_t &next);
    static void scan_dots(const char *string, size_t &next);
#endif  // AP_NOTIFY_SEND_TUNES_TO_GCS_ENABLED
    enum node_mode_t {
        MODE_NORMAL,
        MODE_LEGATO,
        MODE_STACCATO
    } _note_mode;

    void start_silence(float duration);
    void start_note(float duration, float frequency, float volume);
    char next_char();
    uint16_t next_number();
    size_t next_dots();
    float rest_duration(uint32_t rest_length, uint8_t dots) const;

    // Called when the MML player should start the next action
    void next_action();
};











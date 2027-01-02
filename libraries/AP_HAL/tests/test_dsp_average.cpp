/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  tests of the FFT's sliding window average
 */
#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if HAL_WITH_DSP

#include <AP_HAL/DSP.h>

/*
  a DSP that only runs the sliding window average, fed frames whose bins all hold one value
 */
class DSPAverage : public AP_HAL::DSP {
public:
    FFTWindowState* fft_init(uint16_t window_size, uint16_t sample_rate, uint8_t sliding_window_size) override { return nullptr; }
    void fft_start(FFTWindowState* state, FloatBuffer& samples, uint16_t advance) override {}
    uint16_t fft_analyse(FFTWindowState* state, uint16_t start_bin, uint16_t end_bin, float noise_att_cutoff) override { return 0; }

    // add a frame whose every bin is value to the selected axis's average
    void add_frame(FFTWindowState& fft, float value)
    {
        for (uint16_t i = 0; i < fft._bin_count; i++) {
            fft._freq_bins[i] = value;
        }
        update_average_from_sliding_window(&fft);
    }

protected:
    void vector_max_float(const float* vin, uint16_t len, float* max_value, uint16_t* max_index) const override {}
    float vector_mean_float(const float* vin, uint16_t len) const override { return 0.0f; }
    void vector_scale_float(const float* vin, float scale, float* vout, uint16_t len) const override {}
    void vector_add_float(const float* vin1, const float* vin2, float* vout, uint16_t len) const override {}
};

static const uint16_t WINDOW_SIZE = 16;
static const uint16_t SAMPLE_RATE = 1000;
// as many slots as the 3 axes, so axes sharing one slice counter would each always land on the same
// slot (with 4 they would visit every slot and pass)
static const uint8_t SLIDING_WINDOW_SIZE = 3;

// an FFT state as fft_init() makes one: allocated with new, which zeroes it
static AP_HAL::DSP::FFTWindowState* new_state()
{
    return NEW_NOTHROW AP_HAL::DSP::FFTWindowState(WINDOW_SIZE, SAMPLE_RATE, SLIDING_WINDOW_SIZE);
}

// the power of frame 1 to 8 in every bin: squared, so that the mean of the last frames is not
// also the middle one
static float frame_power(uint8_t frame)
{
    return frame * frame;
}

// the mean of frames 6 to 8, the last SLIDING_WINDOW_SIZE
static const float MEAN_OF_LAST = (36 + 49 + 64) / 3.0f;

// the average is the mean of the last SLIDING_WINDOW_SIZE frames, scaled for the window
TEST(DSPAverage, MeanOfLastFrames)
{
    DSPAverage dsp;
    AP_HAL::DSP::FFTWindowState* fft = new_state();
    ASSERT_NE(fft, nullptr);
    ASSERT_NE(fft->_sliding_window, nullptr);

    for (uint8_t frame = 1; frame <= 8; frame++) {
        dsp.add_frame(*fft, frame_power(frame));
    }
    const float want = MEAN_OF_LAST * fft->_window_scale;
    EXPECT_NEAR(fft->get_freq_bin(3), want, 1e-5f * want);
    delete fft;
}

// axes analysed in turn each average only their own frames
TEST(DSPAverage, AxesAveragedApart)
{
    DSPAverage dsp;
    AP_HAL::DSP::FFTWindowState* fft = new_state();
    ASSERT_NE(fft, nullptr);
    ASSERT_NE(fft->_sliding_window, nullptr);

    for (uint8_t frame = 1; frame <= 8; frame++) {
        for (uint8_t axis = 0; axis < AP_HAL::DSP::NUM_AXES; axis++) {
            fft->select_axis(axis);
            dsp.add_frame(*fft, 100 * axis + frame_power(frame));
        }
    }
    for (uint8_t axis = 0; axis < AP_HAL::DSP::NUM_AXES; axis++) {
        fft->select_axis(axis);
        // the mean of the axis's own last frames
        const float want = (100 * axis + MEAN_OF_LAST) * fft->_window_scale;
        EXPECT_NEAR(fft->get_freq_bin(3), want, 1e-5f * want);
    }
    delete fft;
}

#endif  // HAL_WITH_DSP

AP_GTEST_MAIN()

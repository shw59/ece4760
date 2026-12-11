/**
 * Hunter Adams (vha3@cornell.edu)
 *
 * Takes in microphone input and displays waveform on VGA
 *
 * VGA CONNECTIONS
 *  - GPIO 16 ---> VGA Hsync
 *  - GPIO 17 ---> VGA Vsync
 *  - GPIO 18 ---> 470 ohm resistor ---> VGA Green
 *  - GPIO 19 ---> 330 ohm resistor ---> VGA Green
 *  - GPIO 20 ---> 330 ohm resistor ---> VGA Blue
 *  - GPIO 21 ---> 330 ohm resistor ---> VGA Red
 *  - RP2040 GND ---> VGA GND
 *
 * MICROPHONE
 *  - GPIO 28 ---> Mic output [0-3.3V] (ADC channel 2)
 *
 * KEYPAD CONNECTIONS
 *  - GPIO 9   -->  330 ohms  --> Pin 1 (button row 1)
 *  - GPIO 10  -->  330 ohms  --> Pin 2 (button row 2)
 *  - GPIO 11  -->  330 ohms  --> Pin 3 (button row 3)
 *  - GPIO 12  -->  330 ohms  --> Pin 4 (button row 4)
 *  - GPIO 13  -->     Pin 5 (button col 1)
 *  - GPIO 14  -->     Pin 6 (button col 2)
 *  - GPIO 15  -->     Pin 7 (button col 3)
 *
 * SERIAL CONNECTIONS
 *  - GPIO 0        -->     UART RX (white)
 *  - GPIO 1        -->     UART TX (green)
 *  - RP2040 GND    -->     UART GND
 */

// Include standard libraries
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
// Include PICO libraries
#include "pico/stdlib.h"
#include "pico/multicore.h"
// Include hardware libraries
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "hardware/adc.h"
// Include custom libraries
#include "VGA/vga16_graphics_v3.h"
#include "YIN/yin.h"
#include "pt_cornell_rp2040_v1_4.h"

// ==========================================
// === pins
// ==========================================

// PWM wrap value and clock divide value
// For a CPU rate of 150 MHz, this gives
// a PWM frequency of 1 kHz.
#define WRAPVAL 6000
#define CLKDIV 25.0f
// GPIO we're using for PWM
#define PWM_OUT 5

// Variable to hold PWM slice number
uint slice_num;
uint chan;

// PWM duty cycle
volatile int control;
volatile int old_control;

// microphone
#define ADC_PIN 28
#define ADC_MUX 2
#define PWM_OUT 5
// motor
#define PUL_PIN 4
#define DIR_PIN 3
#define ENA_PIN 2

// encoder
#define ENCODER_A 6
#define ENCODER_B 7
#define SW 8

// buttons
#define GREEN_SQUARE 12  // E2
#define BLACK_CIRCLE 27  // A2
#define BLUE_SQUARE 26   // D3
#define YELLOW_CIRCLE 13 // G3
#define BLUE_CIRCLE 14   // B3
#define GREEN_CIRCLE 15  // E4
// #define STOP_BUTTON 8   // disable motor

// LEDs
#define LED_PIN 25
#define E2_LED 0
#define A2_LED 1
#define D3_LED 9
#define G3_LED 10
#define B3_LED 11
#define E4_LED 22
// #define STOP_LED we don't have enough GPIOs rip
int led_arr[6] = {E2_LED, A2_LED, D3_LED, G3_LED, B3_LED, E4_LED};

// ==========================================
// === sampling / plot parameters
// ==========================================
#define SAMPLE_RATE_HZ 20000
#define SAMPLE_PERIOD_US (1000000 / SAMPLE_RATE_HZ)

// Only every DECIMATION-th sample is stored for display
// (like "threshold" in the PID code). Time shown on screen =
// PLOT_WIDTH * DECIMATION / SAMPLE_RATE_HZ seconds.
#define THRESHOLD 1

// We will start drawing at column 81
#define LEFT_EDGE 81
// Place the plot
#define PLOT_WIDTH 530
#define PLOT_TOP 110
#define PLOT_BOTTOM 430
#define PLOT_HEIGHT (PLOT_BOTTOM - PLOT_TOP)

// ==========================================
// === motor parameters
// ==========================================
#define STEP_PHASE_DELAY 50 // 10kHz pulse frequency (us)
#define DIR_SETUP_US 10     // delay after changing DIR before stepping
#define PULSES_PER_CLICK 16 // microsteps per encoder click (tune this)

// Software debouncing: edges closer together than this are ignored
#define ENC_DEBOUNCE_US 2000     // encoder A (increase if you still see double counts)
#define SW_DEBOUNCE_US 50000     // push button (50 ms)
#define BUTTON_DEBOUNCE_US 50000 // push buttons

// ==========================================
// === shared data
// ==========================================
// motor variables
volatile int32_t count = 0;         // encoder clicks (+ clockwise, - counter-clockwise)
volatile int32_t dir = 0;           // tracks current dirction motor is set to rotate
volatile int32_t target = 0;        // desired position in microsteps
volatile bool motor_enabled = true; // toggled by the button
static int32_t position = 0;        // tracks microsteps taken since program start

// Circular display buffer (raw 12-bit ADC values)
uint16_t mic_buf[PLOT_WIDTH];

#define YIN_SAMPLES 1024
int16_t yin_buf[YIN_SAMPLES];
volatile int yin_idx = 0;
volatile bool yin_ready = false;

// Pointer to head of buffer (oldest sample)
volatile int head = 0;

// Decimation counter ("throttle" in the PID code)
volatile int throttle = 0;

// Most recent sample
volatile uint16_t latest_sample = 0;

// Pitch
#define E2_PITCH 82.41 // low e
#define A2_PITCH 110
#define D3_PITCH 146.83
#define G3_PITCH 196
#define B3_PITCH 246.94
#define E4_PITCH 329.63 // high e
float pitch_arr[6] = {E2_PITCH, A2_PITCH, D3_PITCH, G3_PITCH, B3_PITCH, E4_PITCH};
int string_idx = 4; // index for pitch array where 0 is E2 and 5 is E4
const char *pitch_names[] = {"E2", "A2", "D3", "G3", "B3", "E4"};
volatile float pitch = -1;

typedef enum
{
  LISTEN,    // waiting for pitch
  MOVE,      // moving motor
  SETTLE,    // stop moving, will go to listen to check for pitch again, then go to move if not tuned and done if tuned
  DONE       // finished tuning
} TuneState; // state machine for tuner

volatile TuneState state = LISTEN;
const char *state_names[] = {"LISTEN", "MOVE", "SETTLE", "DONE"};

#define IN_TUNE_CENTS 1.0f   // cent range to be considered in tune
#define MAX_CORR_CENTS 50.0f // safety clamp per move
volatile bool pitch_ready = 0;
uint32_t settle_start;
#define NUM_EST 5         // number of pitch estimates used to calculate median
float estimates[NUM_EST]; // array of pitch estimates
volatile int est_idx = 0; // index for estimates array

#define MAX_RANGE 10.0f // max range of cents within the pitch estimates; set arbitrarily
// Steps
#define NOTCH 16.67 // CENTS PER NOTCH FROM THE TUNING APP
#define E2_STEPS (20.0f / NOTCH)
#define A2_STEPS (24.0f / NOTCH)
#define D3_STEPS (24.0f / NOTCH)
#define G3_STEPS (63.0f / NOTCH)
#define B3_STEPS (42.0f / NOTCH)
#define E4_STEPS (68.0f / NOTCH)
float steps_arr[6] = {E2_STEPS, A2_STEPS, D3_STEPS, G3_STEPS, B3_STEPS, E4_STEPS}; // encoder steps to tune a notch

// Periodicity
volatile float periodicity = 0; // periodicity is how often waveform repeats itself (period) and used to find fundamental freq
#define PROB_GATE 0.90f         // lower limit to help check whether pitch is stable (higher periodicity indicates more stability and consistency in period)

// Manual/Automatic mode
volatile bool manual = false;

// Cents
volatile float err_cents = 0;

// character array
char screentext[40];

static struct repeating_timer sample_timer;

// Display gain: how many times to magnify the signal around the DC bias
#define DISPLAY_GAIN 6
#define ADC_MID 2048
// PWM interrupt service routine
void on_pwm_wrap()
{
  // Clear the interrupt flag that brought us here
  pwm_clear_irq(pwm_gpio_to_slice_num(PWM_OUT));
  // Update duty cycle
  if (control != old_control)
  {
    old_control = control;
    pwm_set_chan_level(slice_num, PWM_CHAN_B, control);
  }
}
#define METER_CENTER 3150      // duty level where needle is centered (calibrate this)
#define METER_SPAN 3000        // counts from center to each end of the scale
#define METER_FULL_CENTS 50.0f // cents error that moves the needle to the end

static void meter_set_cents(float cents)
{
  if (cents > METER_FULL_CENTS)
    cents = METER_FULL_CENTS;
  if (cents < -METER_FULL_CENTS)
    cents = -METER_FULL_CENTS;
  int level = METER_CENTER + (int)(cents * (METER_SPAN / METER_FULL_CENTS));

  if (level < 0)
    level = 0;
  if (level > WRAPVAL)
    level = WRAPVAL;

  pwm_set_chan_level(slice_num, PWM_CHAN_B, level);
}

static inline int adc_to_y(uint16_t v)
{
  int centered = ((int)v - ADC_MID) * DISPLAY_GAIN; // zero-centered, magnified
  int y = (PLOT_TOP + PLOT_HEIGHT / 2) - ((centered * PLOT_HEIGHT) >> 12);
  if (y < PLOT_TOP)
    y = PLOT_TOP; // clamp to the plot area
  if (y > PLOT_BOTTOM)
    y = PLOT_BOTTOM;
  return y;
}

// ==========================================
// === motor helper functions
// ==========================================
static void motor_set_enabled(bool on)
{
  gpio_put(ENA_PIN, (int)(!on));
}

static void motor_init(void)
{
  gpio_init(PUL_PIN);
  gpio_set_dir(PUL_PIN, GPIO_OUT);
  gpio_put(PUL_PIN, 0);

  gpio_init(DIR_PIN);
  gpio_set_dir(DIR_PIN, GPIO_OUT);
  gpio_put(DIR_PIN, dir);

  gpio_init(ENA_PIN);
  gpio_set_dir(ENA_PIN, GPIO_OUT);
  motor_set_enabled(true);
}

// One microstep in the given direction
static void step_once(bool desired_dir)
{
  if ((int)desired_dir != dir)
  {
    gpio_put(DIR_PIN, desired_dir);
    dir = desired_dir;
    sleep_us(DIR_SETUP_US);
  }
  gpio_put(PUL_PIN, 1);
  sleep_us(STEP_PHASE_DELAY);
  gpio_put(PUL_PIN, 0);
  sleep_us(STEP_PHASE_DELAY);
}

// ==========================================
// === GPIO ISR (encoder A and button)
// ==========================================
void gpio_callback(uint gpio, uint32_t events)
{
  static uint32_t last_a_us = 0;
  static uint32_t last_sw_us = 0;
  static uint32_t last_button_us = 0;

  uint32_t now = time_us_32();

  if (gpio == ENCODER_A)
  {
    // debouncing: ignore edges that arrive too soon after the last one
    if (now - last_a_us < ENC_DEBOUNCE_US)
      return;
    last_a_us = now;

    if (gpio_get(ENCODER_B))
    { // clockwise
      count += 1;
      target += PULSES_PER_CLICK;
    }
    else
    { // counter-clockwise
      count -= 1;
      target -= PULSES_PER_CLICK;
    }
  }
  else if (gpio == SW)
  {
    if (now - last_sw_us < SW_DEBOUNCE_US)
      return;
    last_sw_us = now;

    motor_enabled = !motor_enabled;
    motor_set_enabled(motor_enabled);
  }
  else if (gpio == GREEN_SQUARE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 0;
  }
  else if (gpio == BLACK_CIRCLE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 1;
  }
  else if (gpio == BLUE_SQUARE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 2;
  }
  else if (gpio == YELLOW_CIRCLE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 3;
  }
  else if (gpio == BLUE_CIRCLE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 4;
  }
  else if (gpio == GREEN_CIRCLE)
  {
    if (now - last_button_us < BUTTON_DEBOUNCE_US)
      return;
    last_button_us = now;

    string_idx = 5;
  }
  // else if (gpio == STOP_BUTTON)
  // {
  //   if (now - last_button_us < BUTTON_DEBOUNCE_US)
  //     return;
  //   last_button_us = now;

  //   motor_enabled = !motor_enabled;
  //   motor_set_enabled(motor_enabled);
  // }

  if (gpio == GREEN_SQUARE || gpio == BLACK_CIRCLE || gpio == BLUE_SQUARE || gpio == YELLOW_CIRCLE || gpio == BLUE_CIRCLE || gpio == GREEN_CIRCLE)
  {
    state = LISTEN; // switch to listen state to check tune again
    est_idx = 0;
    gpio_put(led_arr[string_idx], 1);
  }
}

// ==========================================
// === sampling ISR (runs on core 0)
// ==========================================
bool sample_callback(struct repeating_timer *t)
{
  uint16_t val = adc_read();
  if (!yin_ready)
  {
    yin_buf[yin_idx++] = (int16_t)val - ADC_MID; // center around 0
    if (yin_idx >= YIN_SAMPLES)
    {
      yin_ready = true; // freeze: ISR stops writing
    }
  }
  latest_sample = val;

  // Increment drawspeed controller
  throttle += 1;
  // Maintain a circular buffer for display
  if (throttle >= THRESHOLD)
  {
    // Zero drawspeed controller
    throttle = 0;

    // Replace oldest data in array with new sample
    mic_buf[head] = val;

    // Move the pointer to the oldest data
    head = ((head + 1) == PLOT_WIDTH) ? 0 : (head + 1);
  }
  return true; // keep repeating
}

// ==========================================
// === draw the static aspects of the display
// ==========================================
void drawAxes()
{
  setTextSize(1);
  setTextColor(WHITE);

  // Vertical axis and ticks (0, 2048, 4095)
  drawVLine(LEFT_EDGE - 1, PLOT_TOP, PLOT_HEIGHT, CYAN);
  drawHLine(LEFT_EDGE - 6, PLOT_BOTTOM, 5, CYAN);
  drawHLine(LEFT_EDGE - 6, PLOT_TOP + PLOT_HEIGHT / 2, 5, CYAN);
  drawHLine(LEFT_EDGE - 6, PLOT_TOP, 5, CYAN);

  sprintf(screentext, "0");
  setCursor(LEFT_EDGE - 30, PLOT_BOTTOM - 4);
  writeString(screentext);
  sprintf(screentext, "2048");
  setCursor(LEFT_EDGE - 50, PLOT_TOP + PLOT_HEIGHT / 2 - 4);
  writeString(screentext);
  sprintf(screentext, "4095");
  setCursor(LEFT_EDGE - 50, PLOT_TOP - 4);
  writeString(screentext);
}

// ==========================================
// === draw thread (runs on core 1)
// ==========================================
static PT_THREAD(protothread_draw(struct pt *pt))
{
  PT_BEGIN(pt);

  static int start;
  static int i;
  char info_str[64];
  char title_str[64];
  char pitch_str[64];
  char exp_pitch_str[64];
  char pitch_status_str[64];

  char status_str[32];
  char count_str[48];
  char cent_str[64];

  // Draw axes
  drawAxes();
  // Copy to other buffer
  copy_buffer_to_other();

  while (1)
  {
    // Wait for a buffer swap
    PT_YIELD_UNTIL(pt, draw_start_signal());

    // Clear the buffer, draw the axes
    clearLowFrame(0, BLACK);
    drawAxes();

    // Draw text
    // sprintf(title_str, "Mic signal: %d Hz, %d ms window",
    //         SAMPLE_RATE_HZ / THRESHOLD,
    //         (int)((1000L * PLOT_WIDTH * THRESHOLD) / SAMPLE_RATE_HZ));

    // sprintf(info_str, "Latest ADC: %d", (int)latest_sample);

    sprintf(exp_pitch_str, "Expected Pitch (%s): %f", pitch_names[string_idx], pitch_arr[string_idx]);
    sprintf(pitch_str, "Actual Pitch: %f", pitch);
    // sprintf(pitch_status_str, state == LISTEN ? "PITCH: WAITING" : "PITCH: READY");
    sprintf(pitch_status_str, "STATE: %s", state_names[state]);
    sprintf(status_str, motor_enabled ? "Motor: ENABLED" : "Motor: DISABLED");
    sprintf(count_str, "Encoder Step Count: %ld", (long)count);
    sprintf(cent_str, "Error in Cents: %f", err_cents);

    // printf("%u\n", latest_sample);
    drawTextAscii(10, 10, exp_pitch_str, WHITE, BLACK);
    drawTextAscii(10, 22, pitch_str, WHITE, BLACK);
    drawTextAscii(10, 34, pitch_status_str, WHITE, BLACK);
    drawTextAscii(10, 46, status_str, motor_enabled ? GREEN : RED, BLACK);
    // drawTextAscii(10, 58, periodicity_str, WHITE, BLACK);
    drawTextAscii(10, 58, count_str, WHITE, BLACK);
    drawTextAscii(10, 70, cent_str, WHITE, BLACK);

    // drawTextAscii(10, 10, title_str, WHITE, BLACK);
    // drawTextAscii(10, 22, info_str, WHITE, BLACK);
    // drawTextAscii(10, 34, exp_pitch_str, WHITE, BLACK);
    // drawTextAscii(10, 46, pitch_str, WHITE, BLACK);
    // // drawTextAscii(10, 58, periodicity_str, WHITE, BLACK);
    // drawTextAscii(10, 58, pitch_status_str, WHITE, BLACK);
    // drawTextAscii(10, 70, status_str, motor_enabled ? GREEN : RED, BLACK);
    // drawTextAscii(10, 82, count_str, WHITE, BLACK);
    // drawTextAscii(10, 94, cent_str, WHITE, BLACK);

    // Plot data oldest-->newest
    start = head;
    int y_prev = adc_to_y(mic_buf[start]);
    for (i = 0; i < PLOT_WIDTH; i++)
    {
      // drawLine(LEFT_EDGE + i - 1, y_prev, LEFT_EDGE + i, adc_to_y(mic_buf[start]), GREEN);
      // y_prev = adc_to_y(mic_buf[start]);
      int y = adc_to_y(mic_buf[start]);
      if (i > 0)
        drawLine(LEFT_EDGE + i - 1, y_prev, LEFT_EDGE + i, y, GREEN);
      y_prev = y;
      // drawPixel(LEFT_EDGE + i, adc_to_y(mic_buf[start]), GREEN);
      start = ((start + 1) == PLOT_WIDTH) ? 0 : (start + 1); // next value in the data array
    }
  }

  PT_END(pt);
}

// Calculate and return the median of array arr with size n
static float median(float *arr, int n)
{
  float lst[NUM_EST];
  memcpy(lst, arr, n * sizeof(float));

  // Insertion sort
  for (int i = 1; i < n; i++)
  {
    int j = i - 1;
    float val = lst[i];

    while (j >= 0 && lst[j] > val)
    {
      lst[j + 1] = lst[j]; // swap places
      j--;
    }
    lst[j + 1] = val;
  }
  return lst[n / 2]; // retrieve median of sorted list
}

// ==========================================
// === core 0 thread: YIN algorithm frequency detection
// ==========================================
static PT_THREAD(protothread_core_0(struct pt *pt))
{
  PT_BEGIN(pt);
  static Yin yin;
  static bool yin_initialized = false;
  if (!yin_initialized)
  {
    // yin = yin_init(YIN_SAMPLES, YIN_SAMPLES / 2, YIN_THRESHOLD, YIN_TAU_MAX);
    yin = yin_init(YIN_SAMPLES, 737, YIN_THRESHOLD, YIN_TAU_MAX);
    yin_initialized = true;
  }

  while (1)
  {
    // toggle gpio 25
    // gpio_put(LED_PIN, !gpio_get(LED_PIN));
    PT_YIELD_UNTIL(pt, yin_ready);

    YinOut out = yin_algorithm(&yin, yin_buf);
    yin_idx = 0;
    yin_ready = false; // re-arm: ISR starts filling again

    if (state == LISTEN && out.pitch > 0 && out.periodicity > PROB_GATE)
    // if (out.pitch != -1 && pitch_ready == 0)
    {
      // for testing, test this piece of code first and then comment this and uncomment the second piece of code
      // pitch = out.pitch;
      // periodicity = out.periodicity;
      // // figure out error in cents
      // float c = fminf(fmaxf(-err_cents, -MAX_CORR_CENTS), MAX_CORR_CENTS);          // [-max, max] for safety
      // int32_t correction = (int32_t)(c * steps_arr[string_idx] * PULSES_PER_CLICK); // * dir_sign[string_idx];
      // target = position + correction;                                               // relative move
      // state = MOVE;

      // UNCOMMENT WHEN TEST DONE... THIS WILL ESTIMATE
      estimates[est_idx++] = out.pitch; // store pitch in estimates array

      if (est_idx == NUM_EST) // once reach max number of estimates recorded
      {
        // check range
        float low = estimates[0];  // find lowest estimate
        float high = estimates[0]; // find highest estimate
        for (int i = 1; i < NUM_EST; i++)
        {
          low = fminf(low, estimates[i]);
          high = fmaxf(high, estimates[i]);
        }
        float range_cents = 1200.0f * log2f(high / low); // number of cents between lowest vs highest estimae

        if (range_cents < MAX_RANGE) // if within the max number of cents in range, pitch is valid/stable enough to find viable median
        {
          pitch = median(estimates, NUM_EST);
          err_cents = 1200.0f * log2f(pitch / pitch_arr[string_idx]); // error in cents comparing actual vs expected pitch
          // float err_cents = 1200.0f * log2f(pitch / expected_pitch);  // + = sharp, - = flat
          meter_set_cents(err_cents);

          if (fabsf(err_cents) < IN_TUNE_CENTS) // within the error range of being in tune
          {
            state = DONE; // done tuning
          }
          else // out of tune
          {
            float c = fminf(fmaxf(-err_cents, -MAX_CORR_CENTS), MAX_CORR_CENTS);          // [-max, max] for safety
            int32_t correction = (int32_t)(c * steps_arr[string_idx] * PULSES_PER_CLICK); // * dir_sign[string_idx];
            target = position + correction;                                               // relative move
            state = MOVE;
          }
        }

        est_idx = 0;

        // printf("\nd': %f", yin.min_diff);
        // printf("\ntau: %f", yin.min_tau);
        // printf("d': %.4f  tau: %d  pitch: %.2f\n", yin.min_diff, yin.min_tau, pitch);

        // WIP need to translate cent error into correct motor correction
        // pegs turn diff directions to tighten or loosen depending on which side of the headstock
        // need to characterize rough steps/cent for each string
        // if tuning down, may need to overshoot because tension settles well when string is tightening
      }
    }
    if (state == SETTLE && (time_us_32() - settle_start >= 300000)) // settle for 300 milliseconds
    {
      state = LISTEN; // switch to listen state to check tune again
      est_idx = 0;
    }
    // if (state == DONE && (time_us_32() - settle_start >= 5000000))
    // {
    //   state = LISTEN; // switch to listen state to check tune again
    //   est_idx = 0;
    // }
  }

  PT_END(pt);
}

// ==========================================
// === motor thread (runs on core 0)
// ==========================================
static PT_THREAD(protothread_motor(struct pt *pt))
{
  PT_BEGIN(pt);

  while (1)
  {
    // Wait until the motor is behind the target
    PT_YIELD_UNTIL(pt, position != target);

    if (!motor_enabled)
    {
      // Driver is released, so drop any pending steps
      position = target;
      if (state == MOVE)
      {
        state = SETTLE;
        settle_start = time_us_32();
      }
    }
    else
    {
      bool desired_dir = target > position;
      step_once(desired_dir);
      position += desired_dir ? 1 : -1;

      if (!manual && position == target && state == MOVE)
      {
        state = SETTLE;
        settle_start = time_us_32();
      }
    }
  }
  PT_END(pt);
}

// ==========================================
// === led thread (runs on core 0)
// ==========================================
static PT_THREAD(protothread_leds(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t last_toggle = 0;
  static bool led_on = false;
  while (1)
  {
    if (state == DONE)
    {
      gpio_put(led_arr[string_idx], 1);
    }
    else if (time_us_32() - last_toggle >= 250000)
    {
      last_toggle = time_us_32();
      led_on = !led_on;
      gpio_put(led_arr[string_idx], led_on); // blink
    }
    PT_YIELD(pt);
  }
  PT_END(pt);
}

// Entry point for core 1
void core1_entry()
{
  pt_add_thread(protothread_draw);
  pt_schedule_start;
}

int main()
{
  // Overclock
  set_sys_clock_khz(150000, true);

  // Initialize stdio
  stdio_init_all();

  // Initialize the VGA screen
  initVGA();

  // Setup the ADC
  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_select_input(ADC_MUX);

  // Setup the motor pins
  motor_init();

  // Encoder pins (A is the interrupt, B is just read inside the ISR)
  gpio_init(ENCODER_A);
  gpio_set_dir(ENCODER_A, GPIO_IN);
  gpio_pull_up(ENCODER_A);

  gpio_init(ENCODER_B);
  gpio_set_dir(ENCODER_B, GPIO_IN);
  gpio_pull_up(ENCODER_B);

  // Encoder button
  gpio_init(SW);
  gpio_set_dir(SW, GPIO_IN);
  gpio_pull_up(SW);

  // E2 Button - Green Square
  gpio_init(GREEN_SQUARE);
  gpio_set_dir(GREEN_SQUARE, GPIO_IN);
  gpio_pull_up(GREEN_SQUARE);

  // A2 Button - Yellow Square
  gpio_init(BLACK_CIRCLE);
  gpio_set_dir(BLACK_CIRCLE, GPIO_IN);
  gpio_pull_up(BLACK_CIRCLE);

  // D3 Button - Blue Square
  gpio_init(BLUE_SQUARE);
  gpio_set_dir(BLUE_SQUARE, GPIO_IN);
  gpio_pull_up(BLUE_SQUARE);

  // G3 Button - Yellow Circle
  gpio_init(YELLOW_CIRCLE);
  gpio_set_dir(YELLOW_CIRCLE, GPIO_IN);
  gpio_pull_up(YELLOW_CIRCLE);

  // B3 Button - Yellow Square
  gpio_init(BLUE_CIRCLE);
  gpio_set_dir(BLUE_CIRCLE, GPIO_IN);
  gpio_pull_up(BLUE_CIRCLE);

  // E4 Button - Yellow Square
  gpio_init(GREEN_CIRCLE);
  gpio_set_dir(GREEN_CIRCLE, GPIO_IN);
  gpio_pull_up(GREEN_CIRCLE);

  // E Stop Button - Red Circle
  // gpio_init(STOP_BUTTON);
  // gpio_set_dir(STOP_BUTTON, GPIO_IN);
  // gpio_pull_up(STOP_BUTTON);

  // One shared callback for both interrupts
  gpio_set_irq_enabled_with_callback(ENCODER_A, GPIO_IRQ_EDGE_FALL, true, &gpio_callback);
  gpio_set_irq_enabled(SW, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(GREEN_SQUARE, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(BLACK_CIRCLE, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(BLUE_SQUARE, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(YELLOW_CIRCLE, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(BLUE_CIRCLE, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(GREEN_CIRCLE, GPIO_IRQ_EDGE_FALL, true);
  // gpio_set_irq_enabled(STOP_BUTTON, GPIO_IRQ_EDGE_FALL, true);

  // Map LED to GPIO port, make it low
  gpio_init(LED_PIN);
  gpio_set_dir(LED_PIN, GPIO_OUT);
  gpio_put(LED_PIN, 0);

  // Initialize LED indicators per string
  gpio_init(E2_LED);
  gpio_set_dir(E2_LED, GPIO_OUT);
  gpio_put(E2_LED, 0);

  gpio_init(A2_LED);
  gpio_set_dir(A2_LED, GPIO_OUT);
  gpio_put(A2_LED, 0);

  gpio_init(D3_LED);
  gpio_set_dir(D3_LED, GPIO_OUT);
  gpio_put(D3_LED, 0);

  gpio_init(G3_LED);
  gpio_set_dir(G3_LED, GPIO_OUT);
  gpio_put(G3_LED, 0);

  gpio_init(B3_LED);
  gpio_set_dir(B3_LED, GPIO_OUT);
  gpio_put(B3_LED, 0);

  gpio_init(E4_LED);
  gpio_set_dir(E4_LED, GPIO_OUT);
  gpio_put(E4_LED, 0);

  // Start the display buffer at mid-scale (flat line)
  for (int k = 0; k < PLOT_WIDTH; k++)
  {
    mic_buf[k] = 2048;
  }

  // Start the sampling ISR on core 0
  add_repeating_timer_us(-SAMPLE_PERIOD_US, sample_callback, NULL, &sample_timer);

  // start core 1
  multicore_reset_core1();
  multicore_launch_core1(core1_entry);
  // PWM
  // Tell GPIO PWM_OUT that it is allocated to the PWM
  gpio_set_function(PWM_OUT, GPIO_FUNC_PWM);

  // Find out which PWM slice is connected to GPIO PWM_OUT (it's slice 2)
  slice_num = pwm_gpio_to_slice_num(PWM_OUT);
  chan = pwm_gpio_to_channel(PWM_OUT); // add

  // Mask our slice's IRQ output into the PWM block's single interrupt line,
  // and register our interrupt handler
  // pwm_clear_irq(slice_num);
  // pwm_set_irq_enabled(slice_num, true);
  // irq_set_exclusive_handler(PWM_IRQ_WRAP, on_pwm_wrap);
  // irq_set_enabled(PWM_IRQ_WRAP, true);

  // This section configures the period of the PWM signals
  pwm_set_wrap(slice_num, WRAPVAL);
  pwm_set_clkdiv(slice_num, CLKDIV);

  // This sets duty cycle
  // pwm_set_chan_level(slice_num, PWM_CHAN_B, 1500);
  pwm_set_chan_level(slice_num, chan, METER_CENTER);
  // Start the channel
  pwm_set_mask_enabled((1u << slice_num));

  // Add core 0 threads
  pt_add_thread(protothread_core_0);
  pt_add_thread(protothread_motor);
  pt_add_thread(protothread_leds);

  // Start scheduling core 0 threads
  pt_schedule_start;
}
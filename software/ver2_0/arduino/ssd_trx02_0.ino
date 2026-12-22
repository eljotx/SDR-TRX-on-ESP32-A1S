//I would like to thank these colleagues for their undoubted contribution to the creation of this project:

//Ian A. Langle, NA5Y, for the inspiration regarding the ESP32A1S and Hilbert filters (see his YouTube
//videos, such as https://www.youtube.com/watch?v=D0EUDRo4Mx0 )

//Phil Schatzmann https://github.com/pschatzmann/arduino-audio-tools for I2S support, filtering,
//and likely for future inspiration

//Jason Mildrum https://github.com/etherkit/si5351arduino for the library EtherKit for si5351

//John M. Wargo https://johnwargo.com/posts/2023/arduino...ple-cores/ for a description of how to use both cores
//of the ESP32 processor

//Matias Hertel https://github.com/mathertel/RotaryEncod...r/examples for handling different encoder modes

//Bodmer https://github.com/Bodmer for the TFT library for esp processors

//Rui Santos https://randomnerdtutorials.com/esp32-tf...1-arduino/ for the practical configuration of the TFT library for ESP
//and the ili9341 display

//Nigel Redmon https://www.earlevel.com/main/2021/09/02...ulator-v3/ for the online biquad filter calculator

//to the software developers at IowaHills (Windows only) https://web.archive.org/web/201711102019...hills.com/ for
// their Hilbert filter calculator (and more)

//Changpuak for amidon core calculator https://www.changpuak.ch/electronics/amidon_toroid_calculator.php


void (*resetFunc)(void) = 0;

//-----------------------------loading required libraries-------------------------------
#include <dummy.h>              //Error Supression Libary
#include "freertos/FreeRTOS.h"  //ESP32 (R.T.O.S) Real Time Operating System
#include "freertos/task.h"      //RTOS Task handler (Controls System Tasks
#include "es8388.h"
#include "FS.h"
#include <SPI.h>
#include <TFT_eSPI.h>  // Hardware-specific library
#include "Wire.h"
#include "si5351.h"
#include <Arduino.h>
#include <RotaryEncoder.h>
#include <EEPROM.h>
#include "esp_dsp.h"
#include "AudioTools.h"
//-----------------------------loading required graphic elements in graph directory-------------------------------
#include ".//graph//g_b.h"
#include ".//graph//g00f.h"
#include ".//graph//g00e.h"
#include ".//graph//g01f.h"
#include ".//graph//g01e.h"
#include ".//graph//g02f.h"
#include ".//graph//g02e.h"
#include ".//graph//g03f.h"
#include ".//graph//g03e.h"
#include ".//graph//g04f.h"
#include ".//graph//g04e.h"
#include ".//graph//g05f.h"
#include ".//graph//g05e.h"
#include ".//graph//g06f.h"
#include ".//graph//g06e.h"
#include ".//graph//g07f.h"
#include ".//graph//g07e.h"
#include ".//graph//g08f.h"
#include ".//graph//g08e.h"
#include ".//graph//g09f.h"
#include ".//graph//g09e.h"
#include ".//graph//g10f.h"
#include ".//graph//g10e.h"
#include ".//graph//g11f.h"
#include ".//graph//g11e.h"
#include ".//graph//g12f.h"
#include ".//graph//g12e.h"
#include ".//graph//g13f.h"
#include ".//graph//g13e.h"
#include ".//graph//g14f.h"
#include ".//graph//g14e.h"
#include ".//graph//g15f.h"
#include ".//graph//g15e.h"
#include ".//graph//save.h"
#include ".//graph//plus.h"
#include ".//graph//minus.h"
#include ".//graph//digit_green.h"
#include ".//graph//digit_gray.h"
#include ".//graph//rect_gray.h"
#include ".//graph//rect_green.h"
#include ".//graph//sq_gray.h"
#include ".//graph//sq_green.h"
#include ".//graph//walet0.h"
#include "hb_24_81.h"        //define hilbert transform
#include ".//graph//en_r.h"  //encoder right/left icons in setup
#include ".//graph//en_l.h"
#include ".//graph//fft_c01.h"  //fft presentation as bar graph
#include ".//graph//fft_c02.h"  //fft presentation as waterfall
#include ".//graph//hetx1.h"    //icon heterodine direct from si5351
#include ".//graph//hetx2.h"    //icon heterodine through IC forming
//#include ".//graph//het_sim.h"  //icon heterodine direct from si5351
//#include ".//graph//het_com.h"  //icon heterodine through IC forming

TaskHandle_t Task0;

#define Arw_color00 0x4208  //0x0000 //0x8410 //0x7BEF  //audio/fft level colors
#define Arw_color01 0x000F  //0x7C30 //0x6CEB
#define Arw_color02 0x001F  //0x7430 //0x3EE7
#define Arw_color03 0x03DF  //0x6C50 //0x07E0
#define Arw_color04 0x05E0  //0x5C92 //0x2FE0
#define Arw_color05 0x07E0  //0x4592 //0x57E0
#define Arw_color06 0x0FE0  //0x25C5 //0x7FE0
#define Arw_color07 0x8FE0  //0x07E0 //0xA760
#define Arw_color08 0xFFE0  //0x47E0 //0xCF60
#define Arw_color09 0xFEE0  //0x87E0 //0xFF70
#define Arw_color10 0xFD20  //0xC7E0 //0xFEA0
#define Arw_color11 0xFC00  //0xFFE0 //0xFD80
#define Arw_color12 0xF800  //0xFE00 //0xFC60
#define Arw_color13 0xF800  //0xFC00 //0xFB40
#define Arw_color14 0xFA3F  //0xFA00 //0xFA00
#define Arw_color15 0xFFFF  //0xF800 //0xF800
//-----------------------------define lp and bp filters-------------------------------
const float b_lpf24_36[] = { 0.13109923, 0.26219847, 0.13109923 };  //biquad lpf 24kHz sampling, 3600Hz f max
const float a_lpf24_36[] = { 1.0, -0.74774808, 0.27214502 };

const float b_lpf24_24[] = { 0.06745228, 0.13490457, 0.06745228 };  //biquad lpf 24kHz sampling, 2400Hz f max
const float a_lpf24_24[] = { 1.0, -1.14292982, 0.41273895 };

const float b_bpf24_8_6[] = { 0.01703090, 0.0, -0.01703090 };  //biquad bpf 24kHz sampling, 800Hz central freq
const float a_bpf24_8_6[] = { 1.0, -1.92297774, 0.96593821 };

const int fft_size = 256;  //fft resolution, bin number = fft_size/2

//-----------------------------some audio definition and basic actions-------------------------------
uint16_t sample_rate = 24000;
uint16_t channels = 2;
uint16_t bits_per_sample = 16;  // or try with 24 or 32
AudioInfo info(sample_rate, channels, bits_per_sample);
I2SStream i2s;
MultiOutput multiOutput;
VolumeMeter volumeMeter;
StreamCopy copier;
FilteredStream<int16_t, float> inFiltered;

//-----------------------------Basic TFT and touch screen action-------------------------------
TFT_eSPI tft = TFT_eSPI();  // Invoke custom library
// This is the file name used to store the calibration data
// You can change this to create new calibration files.
// The SPIFFS file name must start with "/".
#define CALIBRATION_FILE "/TouchCalData1"
// Set REPEAT_CAL to true instead of false to run calibration
// again, otherwise it will only be done once.
// Repeat calibration if you change the screen rotation.
#define REPEAT_CAL false

//-----------------------------Some program and ports definitions-------------------------------
#define But_x 284
#define But_y 17
#define But_sp_y 40  // X and Y gap
#define PIN_IN1 36   //Rotary encoder pin definition
#define PIN_IN2 39
#define RxTx_port 14  //port Rx/TX
#define Cwk_port 12   //port CW keying
#define Cwt_port 2    //CW ton 800Hz
#define Arw 34
#define But2s 4
#define RxTx_led_x 232
#define RxTx_led_y 13
#define Cws_x 224
#define Cws_y 124

//-----------------------------I2C hardware definitions-------------------------------
#define Bpf_addr 0x20  //Bpf addr PCF8574 32d
#define Lpf_addr 0x27  //Lpf addr PCF8574 swtich addr 39d
#define Att_addr 0x23  //RF addr PCF8574 attenuator addr 35d
#define Brg_addr 0x68  //Bridge addr addr MCP3424

//-----------------------------Rotary encoder definition-------------------------------
//RotaryEncoder encoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::TWO03);
//RotaryEncoder encoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::FOUR0);
RotaryEncoder *encoder = nullptr;
IRAM_ATTR void checkPosition() {
  encoder->tick();  // just call tick() to check the state.
}
// Setup a RotaryEncoder with 4 steps per latch for the 2 signal input pins:
//RotaryEncoder encoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::FOUR3);//
// Setup a RotaryEncoder with 2 steps per latch for the 2 signal input pins:
//RotaryEncoder encoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::TWO03);

//-----------------------------Some grafics settings-------------------------------
#define BigFont &FreeMonoBold18pt7b
#define SmallFont &FreeSans9pt7b

//-----------------------------definitions of program constants and variables-------------------------------
String callsign;
String F1_str;
String F2_str;
String Fstrtmp;
String Fstrtmp1;
uint16_t Bgr_color = TFT_BLACK;
uint16_t Freq_color = TFT_BLUE;
uint16_t But_color = TFT_BLUE;
uint16_t But_text = TFT_YELLOW;
uint16_t But_active = TFT_MAGENTA;
uint16_t But_normal = TFT_GREEN;
TFT_eSPI_Button Freq;
TFT_eSPI_Button CwSsb;
TFT_eSPI_Button UpDn;
TFT_eSPI_Button Rit;
TFT_eSPI_Button Opt1;
TFT_eSPI_Button Opt2;
TFT_eSPI_Button Opt3;
TFT_eSPI_Button Save;
TFT_eSPI_Button Plus;
TFT_eSPI_Button Minus;
TFT_eSPI_Button Call;
TFT_eSPI_Button Corre;
TFT_eSPI_Button Cwdelay;
TFT_eSprite img = TFT_eSprite(&tft);  //fft image declaration
uint16_t t_x = 0, t_y = 0;            // To store the touch coordinates
bool CwSsb_state = true;
bool UpDn_state = true;
byte Att_value = 0x00;
bool Rit_state = false;
bool Menu_state = false;
bool Option_state = false;
bool Step_state = false;
bool RxTx_state = 0;  //receive/transmit
bool Setup_state = false;
bool isFirst = true;
bool isFilterChanged = true;
bool rxtx_checked = true;
bool swr_pwr = false;  //display swr/pwr during transmission
bool forw_state = false;
bool back_state = false;
bool forw_started = false;
bool back_started = false;
bool rit = false;
bool ch_band_dir = false;  //if band is changed up (0) or down (1)
bool wf_bar = false;       //fft as waterfall or bar graf
bool het_source = 0;       //heterodine direct from si5351 or if 1 throught IC forming

unsigned long long F1 = 350000000ULL;  //basic freq
unsigned long long F2 = 700000000ULL;  //spare freq
unsigned long long F03 = 350000000ULL;
unsigned long long F07 = 700000000ULL;
unsigned long long F10 = 1010000000ULL;
unsigned long long F14 = 1400000000ULL;
unsigned long long F18 = 1806800000ULL;
unsigned long long F21 = 2100000000ULL;
unsigned long long F24 = 2489000000ULL;
unsigned long long F28 = 2800000000ULL;
unsigned long long Frit;
unsigned long long Ftmp;
unsigned long long Step[] = { 2000ULL, 10000ULL, 100000ULL, 1000000ULL, 10000000ULL, 100000000ULL };
const char *Step_txt[] = { " 20Hz", "100Hz", " 1kHz", "10kHz", " 100k", " 1MHz" };
signed long long Corr;  // definicja zmiennej korekcji Si5351
unsigned long long pll_freq = 90000000000ULL;
unsigned long long pll_tmp = 0;
unsigned long long pll_div;
int Step_index = 1;
int Filter_index = 0;        //0 - 3600Hz LPF, 1 - 2400Hz LPF, 2 - 800Hz Q=6 BPF
unsigned long delay1 = 200;  //arw meter/fft frequency = 1000/delay1
unsigned long delay2 = 30;
unsigned long delay3 = 5;    //used for button/function establish
unsigned long delay4 = 350;  // tx/rx blocking
unsigned long delay5 = 333;
signed long TxRx_delay;  // = 500;  //delay when change from Tx to Rx in cw
unsigned long oldMs1 = 0;
unsigned long oldMs2 = 0;
unsigned long oldMs3 = 0;
unsigned long oldMs4 = 0;
unsigned long oldMs5 = 0;
unsigned long curMs1;  //some delays
unsigned long curMs2;
int Band_index = 0;  // 0-3.5MH, 1-7zMHz, .....7-28MHz
int Band_index_old = Band_index;
const char *Band_txt[] = { "3.5", "7.0", "10.1", "14.0", "18.0", "21", "24.9", "28.0" };
int El_key_time[] = { 240, 200, 171, 150, 133, 120, 109, 100, 92, 86, 80, 75, 71, 67, 63, 60, 57, 55, 52, 50, 48 };  //21 speeds (dot time [ms]) from 5 to 25 groups/min
int El_key_speed = 9;                                                                                                //El_key_speed initial 14 (9+6) groups/min
int16_t x_of = 2;
int16_t y_of = 2;
int m_digit = 0;
int m_digit_old = m_digit;
int Arw_level = 0;
int Arw_level_old = Arw_level;
int Arw_read_old = 0;
int buttonFirst;
int butpress;
byte Arw_table[52];  //initial arw levels with zero
byte Arw_index = 52;
byte data_s;
byte rot_enc = 0;  //encoder rotation 0-> right, 1-> left

float forw;  //PWR/SWR variable def
float back;
float swr;
float pwr;
int hiByte;
int loByte;
int cfByte;
char buf[16];  //
char freqBuf[16];

//S scale: S1-0.2uV,S2-0.4uV,S3-0.8uV,S4-1.6uV,S5-3.2uV,S6-6.3uV,S7-12.6uV,S8-25.1uV
//S9-50.2uV,S9+10-160uV,S9+20-500uV,S9+30-1.5mV,S9+40-5mV,S9+50-15mV,S9+60-50mV

// Define si5351 instance
Si5351 *si5351;
// Define Two I2C channels
TwoWire wire0(0);
TwoWire wire1(1);  ///

//some fft graph definitions
#define wf_width 215   //waterfall width
#define wf_height 41   //waterfall height
const int wf_x = 19;   //waterfall x start
const int wf_y = 186;  //waterfall y start

String version = "ver 2.0";  //current software version

// Bufory dla natywnego ESP-DSP Complex FFT (wymagają alokacji)
//Buffers for native ESP-DSP Complex FFT (require allocation)
float *dsp_complex_buffer = nullptr;
uint16_t sample_counter = 0;
volatile bool fftDataReady = false;
float globalFullAmplitudes[fft_size] = { 0 };

// Funkcja wywoływana bezpośrednio przez MultiOutput w celu przechwycenia danych I oraz Q i wyliczenia fft
// Function called directly by MultiOutput to capture I and Q data and calculate the FFT
size_t writeDataCallback(const uint8_t *data, size_t len) {
  if (fftDataReady) return len;  // Czy dane gotowe?; Are the data ready?

  int16_t *samples = (int16_t *)data;
  size_t total_samples = len / sizeof(int16_t);

  // Próbki w pamięci idą splecione z MultiOutput: I0, Q0, I1, Q1, I2, Q2...
  // Samples in memory are interleaved with MultiOutput: I0, Q0, I1, Q1, I2, Q2...
  for (size_t i = 0; i < total_samples; i += 2) {
    if (sample_counter < fft_size) {
      // Przepisanie I oraz Q rzutując na typ float
      // Rewriting I and Q by casting to type float
      dsp_complex_buffer[2 * sample_counter] = (float)samples[i];          // Real (I)
      dsp_complex_buffer[2 * sample_counter + 1] = (float)samples[i + 1];  // Imag (Q)
      sample_counter++;
    }
    if (sample_counter >= fft_size) {
      // Jeśli bufor jest pełny (256 par I/Q) -> Wykonanie sprzętowego Complex FFT
      // If the buffer is full (256 I/Q pairs) -> Perform hardware-based Complex FFT
      dsps_fft2r_fc32(dsp_complex_buffer, fft_size);
      dsps_bit_rev_fc32(dsp_complex_buffer, fft_size);
      // Obliczanie amplitud dla wszystkich binów (dodatnich i ujemnych)
      // Calculating amplitudes for all bins (positive and negative)
      for (int k = 0; k < fft_size; k++) {
        float real_part = dsp_complex_buffer[2 * k];
        float imag_part = dsp_complex_buffer[2 * k + 1];
        globalFullAmplitudes[k] = sqrtf(real_part * real_part + imag_part * imag_part);
      }
      fftDataReady = true;
      sample_counter = 0;
    }
  }
  return len;
}

// Gotowe instancje filtrów utworzone raz przy starcie (zero alokacji podczas pracy!):
FilterChain<float, 2> filter0_hilbert({ new BiQuadDF2<float>(b_lpf24_36, a_lpf24_36), new FIR<float>(hilbert_24_81) });
FilterChain<float, 2> filter0_delay({ new BiQuadDF2<float>(b_lpf24_36, a_lpf24_36), new FIR<float>(coeffs_delay_81) });

FilterChain<float, 2> filter1_hilbert({ new BiQuadDF2<float>(b_lpf24_24, a_lpf24_24), new FIR<float>(hilbert_24_81) });
FilterChain<float, 2> filter1_delay({ new BiQuadDF2<float>(b_lpf24_24, a_lpf24_24), new FIR<float>(coeffs_delay_81) });

FilterChain<float, 2> filter2_hilbert({ new BiQuadDF2<float>(b_bpf24_8_6, a_bpf24_8_6), new FIR<float>(hilbert_24_81) });
FilterChain<float, 2> filter2_delay({ new BiQuadDF2<float>(b_bpf24_8_6, a_bpf24_8_6), new FIR<float>(coeffs_delay_81) });

// Definicja pośrednika z klasy CallBack do odbioru danych z MultiOutput
// Definition of an intermediary using the CallBack class to receive data from MultiOutput
CallbackStream iqReceiver;
//------------------------------------------------------------------------------------------

void setup(void) {

  // Use serial port
  Serial.begin(115200);

  //Complex FFT commands
  // Inicjalizacja struktur sprzętowych ESP-DSP dla Complex FFT
  // Initialization of ESP-DSP hardware structures for Complex FFT
  dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);
  // Alokacja pamięci dla bufora zespolonego (rozmiar: fft_size * 2 wartości float)
  // Memory allocation for a complex buffer (size: fft_size * 2 float values)
  dsp_complex_buffer = (float *)heap_caps_malloc(fft_size * 2 * sizeof(float), MALLOC_CAP_DMA);
  // Przypisanie funkcji callback do strumienia odbiorczego
  // Assigning a callback function to the receiving stream
  iqReceiver.setWriteCallback(writeDataCallback);  //

  // A/D initial settings
  analogSetAttenuation(ADC_11db);  // Sets range up to approx 3.3V

  //some pin definitions
  pinMode(RxTx_port, OUTPUT);
  pinMode(Cwk_port, OUTPUT);
  pinMode(Cwt_port, OUTPUT);
  digitalWrite(Cwt_port, LOW);
  analogWriteFrequency(Cwt_port, 800);  //setting cw ton frequency
  analogWrite(Cwt_port, 0);             //ton generator off

  //initialize eeprom with size 20 bytes for save data between restart
  EEPROM.begin(20);
  //Reading data from EEPROM when system started
  callsign = "";
  for (int it = 0; it < 7; it++) {  //callsign read
    char callch = EEPROM.read(it);
    callsign = callsign + (char)callch;
  }
  if (EEPROM.read(7) == 1) {  //Si5351 correction read
    Corr = -EEPROM.read(8) * 255 + EEPROM.read(9);
  } else {
    Corr = EEPROM.read(8) * 255 + EEPROM.read(9);
  }
  TxRx_delay = EEPROM.read(10) * 255 + EEPROM.read(11);  //Tx -> Rx delay read
  rot_enc = EEPROM.read(12);                             //rotary encoder direction read
  het_source = EEPROM.read(13);                          //heterodyne source read, if 0 - si5351 direct, if 1 - 7486+7474 forming

  //defining encoder mode and interrupts
  // use FOUR3 mode when PIN_IN1, PIN_IN2 signals are always HIGH in latch position.
  encoder = new RotaryEncoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::FOUR3);
  // use FOUR0 mode when PIN_IN1, PIN_IN2 signals are always LOW in latch position.
  //encoder = new RotaryEncoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::FOUR0);
  // use TWO03 mode when PIN_IN1, PIN_IN2 signals are both LOW or HIGH in latch position.
  //encoder = new RotaryEncoder(PIN_IN1, PIN_IN2, RotaryEncoder::LatchMode::TWO03);
  // register interrupt routine
  attachInterrupt(digitalPinToInterrupt(PIN_IN1), checkPosition, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_IN2), checkPosition, CHANGE);

  //I2C pin definiton for channel 0 and channel 1
  wire0.setPins(33, 32);
  wire1.setPins(13, 15);  //SDA,SCL
  si5351 = new Si5351(&wire1);
  si5351->init(SI5351_CRYSTAL_LOAD_8PF, 0, 0);
  si5351->set_correction(Corr, SI5351_PLL_INPUT_XO);
  si5351->set_ms_source(SI5351_CLK0, SI5351_PLLA);
  si5351->set_ms_source(SI5351_CLK1, SI5351_PLLA);
  si5351->drive_strength(SI5351_CLK0, SI5351_DRIVE_4MA);
  si5351->drive_strength(SI5351_CLK1, SI5351_DRIVE_4MA);
  si5351->drive_strength(SI5351_CLK2, SI5351_DRIVE_4MA);
  si5351->output_enable(SI5351_CLK0, 1);
  if (het_source == 0) {
    si5351->output_enable(SI5351_CLK1, 1);  //both si5351 outputs used
  } else {
    si5351->output_enable(SI5351_CLK1, 0);  //only one si53
  }
  si5351->output_enable(SI5351_CLK2, 0);
  set_Freq(0);  //start si5351 with frequency F1

  // Defining audio and codec
  es_dac_output_t output = (es_dac_output_t)(DAC_OUTPUT_LOUT1 | DAC_OUTPUT_LOUT2 | DAC_OUTPUT_ROUT1 | DAC_OUTPUT_ROUT2);
  //es_adc_input_t input = ADC_INPUT_LINPUT1_RINPUT1;
  es_adc_input_t input = ADC_INPUT_LINPUT2_RINPUT2;
  es8388 codec;
  codec.begin(&wire0);
  codec.config(bits_per_sample, output, input, 90);

  // starting I2S input/output
  auto config = i2s.defaultConfig(RXTX_MODE);
  config.sample_rate = sample_rate;
  config.bits_per_sample = bits_per_sample;
  config.channels = 2;
  config.i2s_format = I2S_STD_FORMAT;
  config.pin_ws = 25;
  config.pin_bck = 27;
  config.pin_data = 26;
  config.pin_data_rx = 35;
  config.pin_mck = 0;
  config.buffer_size = 512;  // Zwiększ rozmiar pojedynczego bufora DMA (domyślnie bywa 256 lub 512)
  config.buffer_count = 6;
  i2s.begin(config);


  //Initialize the VolumeMeter wrapper
  volumeMeter.begin(info);
  volumeMeter.setStream(i2s);

  //filters settings
  inFiltered.begin(info);
  //inFiltered.setFilter(0, new FilterChain<float, 2>({ new BiQuadDF2<float>(b_lpf24_36, a_lpf24_36), new FIR<float>(hilbert_24_81) }));
  //inFiltered.setFilter(1, new FilterChain<float, 2>({ new BiQuadDF2<float>(b_lpf24_36, a_lpf24_36), new FIR<float>(coeffs_delay_81) }));
  inFiltered.setFilter(1, &filter0_hilbert);
  inFiltered.setFilter(0, &filter0_delay);
  inFiltered.setOutput(volumeMeter);

  //MultiOutput settings and start
  multiOutput.add(iqReceiver);
  multiOutput.add(inFiltered);
  multiOutput.begin(info);
  copier.begin(multiOutput, i2s);

  //Waterfall initial definitions
  img.createSprite(wf_width, wf_height);  //RAM allocation for waterfall
  img.fillSprite(TFT_BLACK);              //waterfall fill with black

  //initial pin diode attenuator setting to minimal attenuation
  data_s = Att_value;  // FE, FD, FB, F7

  //initial setting i2c pripheries
  wire1.beginTransmission(Att_addr);  //Initial setting for RF Attn
  wire1.write(data_s);                // FE, FD, FB, F7
  wire1.endTransmission();
  wire1.beginTransmission(Bpf_addr);  //Initial setting for Bpf
  wire1.write(0x01);                  // 255-1=254 - P0 (3.5MHz) = HIGH, 255-2=253 - P1 (7MHz) = HIGH, .... 255-128=127 - P7 (28MHz) = HIGH
  wire1.endTransmission();
  wire1.beginTransmission(Lpf_addr);  //Initial setting for Lpf
  wire1.write(0x01);                  // 255-1=254 - P0 (4MHz) = HIGH, 255-2=253 - P1 (8MHz) = HIGH, 255-4=251 - P2 (16MHz), 255-8=247 - P3 (32MHz) = HIGH
  wire1.endTransmission();

  // FFT initial settings
  tft.init();          //Initialise the TFT screen
  tft.setRotation(1);  // Set the rotation before we calibrate
  touch_calibrate();   // Calibrate the touch screen and retrieve the scaling factors

  intro();                    //Walet picture on the starting screen
  tft.fillScreen(TFT_BLACK);  // Clear the screen to black
  tft.setSwapBytes(true);     //little endian settings for graphics

  //Drawing some elements on display
  tft.drawRect(0, 0, 245, 124, TFT_WHITE);   //meter frame
  tft.pushImage(0, 183, 245, 55, fft_c01);   //fft frame -> initial as bar graph
  tft.pushImage(x_of, y_of, 240, 120, g_b);  // Draw a bitmap
  delay(150);

  // Arw meter initial settings
  Meter(0, 0);

  // Draw keypad on right side panel (freq, cw/ssb, up/dn ....)
  drawKeypad();
  tft.setTextDatum(ML_DATUM);  // Use middle left corner as text coord datum
  tft.setFreeFont(BigFont);
  tft.setTextColor(But_text);  // Set the font colour
  F1_str = Fstring(F1);
  tft.drawString(F1_str, 10, 140);
  tft.setTextColor(But_normal);
  tft.drawString(F1_str.substring(7, 8), 10 + 7 * 21, 140);
  tft.setTextColor(But_text);
  tft.setFreeFont(SmallFont);
  tft.setTextDatum(ML_DATUM);
  tft.setFreeFont(SmallFont);
  F2_str = Fstring(F2);
  tft.drawString("F2 " + F2_str, 10, 165);
  tft.setTextDatum(C_BASELINE);
  tft.drawString(callsign, 122, 116);
  tft.setTextColor(But_normal);
  tft.setTextDatum(ML_DATUM);

  //tft.drawString("Step " + Step_txt[Step_index], 150, 165);
  snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);  //
  tft.drawString(buf, 150, 165);                                //

  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(But_text);
  tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
  tft.drawString(Band_txt[Band_index], But_x, But_y + 10);
  Band_Freq(Band_index);  //Setting band start freq
  RfFiltersSet();         //setting filters accordign to the band

  tft.drawString("CW", But_x, But_y + But_sp_y + 10);
  tft.drawString("F2=F1", But_x, But_y + 3 * But_sp_y + 10);
  tft.drawString("3.6k", But_x, But_y + 4 * But_sp_y + 10);
  tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
  tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_GREEN);          //green lamp whet RX
  tft.drawString(String(El_key_speed + 5) + "G", Cws_x, Cws_y);  //show actual CW speed

  //checking if setup invoked
  if ((buttonPressed() < 7)) {
    Settings();  //run setup
  }

  //creating a task that executes the Task0code() function, with priority 1 and executed on core 0
  //xTaskCreatePinnedToCore(Task0code, "Task0", 100000, NULL, 1, &Task0, 0);
  xTaskCreatePinnedToCore(Task0code, "Task0", 16394, NULL, 1, &Task0, 0);
  //xTaskCreatePinnedToCore(Task0code, "Task0", 10240, NULL, 2, &Task0, 1);
}
//------------------------------------------------------------------------------------------

void loop(void) {

  //butpress = buttonPressed();
  if (buttonPressed() > 3) {  //detection Rx or Tx -> Rx mode
                              //if (butpress > 3) {
    if (rxtx_checked == false) {
      if (millis() - oldMs4 > delay4) {  //delay for blocking tx/rx state
        wire1.beginTransmission(Att_addr);
        wire1.write(data_s);
        wire1.endTransmission();
        rxtx_checked = true;
      }
    }

    butpress = buttonPressed();
    if ((butpress == 4) || (butpress == 6)) {  //change band with buttons
      if (butpress == 6) {
        delay(30);
        butpress = buttonPressed();
        if (butpress == 6) {
          Band_index = Band_index - 1;  //change band lower
          ch_band_dir = true;           //band lower flag = true
          if (Band_index < 0) {
            Band_index = 7;
          }
          Band_Freq(Band_index);
          RfFiltersSet();
          delay(250);
        }
      } else {
        delay(30);
        butpress = buttonPressed();
        if (butpress == 4) {
          ch_band_dir = false;
          Band_index = Band_index + 1;
          if (Band_index > 7) {
            Band_index = 0;
          }
          Band_Freq(Band_index);
          RfFiltersSet();
          delay(250);
        }
      }
    }



    curMs1 = millis();
    curMs2 = curMs1;
    if ((curMs1 - oldMs1) > delay1) {
      //measure and show arw level
      int Arw_read = (2 * volumeMeter.volume() + Arw_read_old) / 3;
      Arw_read_old = Arw_read;
      if (Arw_read < 30) { Arw_level = 0; }         //20 fft -> 0.1
      else if (Arw_read >= 30 and Arw_read < 65) {  //0.1 - 0.26
        Arw_level = 1;
      }                                             //30
      else if (Arw_read >= 65 and Arw_read < 80) {  //0.26 - 0.35
        Arw_level = 2;
      } else if (Arw_read >= 80 and Arw_read < 95) {  //0.35 - 0.43
        Arw_level = 3;
      }                                              //50
      else if (Arw_read >= 95 and Arw_read < 150) {  //0.43 - 0.84
        Arw_level = 4;
      } else if (Arw_read >= 150 and Arw_read < 260) {  //0.84 - 1.48
        Arw_level = 5;
      }                                               //140
      else if (Arw_read >= 260 and Arw_read < 420) {  //1.48 - 2.53
        Arw_level = 6;
      } else if (Arw_read >= 420 and Arw_read < 610) {  //2.53 - 3.7
        Arw_level = 7;
      }                                                //1250
      else if (Arw_read >= 610 and Arw_read < 1800) {  //3.7 - 11.0
        Arw_level = 8;
      } else if (Arw_read >= 1800 and Arw_read < 4500) {  //11.0 - 29.8
        Arw_level = 9;
      }                                                  //2600
      else if (Arw_read >= 4500 and Arw_read < 14000) {  //29.8 - 86.2
        Arw_level = 10;
      } else if (Arw_read >= 14000 and Arw_read < 30000) {  //86.2 - 200
        Arw_level = 11;
      }
      //else if (Arw_read >= 30000 and Arw_read < 2880) {Arw_level = 13; }
      //else if (Arw_read >= 2880 and Arw_read < 3000) { Arw_level = 14; }
      else if (Arw_read >= 30000) { Arw_level = 15; }  // >200
      Meter(Arw_level_old, Arw_level);
      Arw_level_old = Arw_level;

      //show fft bar graph or waterfall
      int bar;
      int color;
      if (fftDataReady) {
        if (wf_bar == false) {
          tft.fillRect(19, 186, 224, 41, TFT_BLACK);  //cleaning graph space
        }
        //idx: 0 - dc, 1 - 127 negative freq bins (used bins 1-107, 255 - 128 positive freq bins (used 255 - 149)
        //idx1: positive 1-107,negative 1-107 -> 109-216
        int idx1;
        for (int idx = 1; idx < 216; idx = idx + 1) {
          if (idx < 108) {
            idx1 = idx;
          } else if (idx > 108) {
            idx1 = 364 - idx;
          }
          if (globalFullAmplitudes[idx1] < 2900) {
            bar = 1;
            color = Arw_color00;
          } else if (globalFullAmplitudes[idx1] >= 2900 && globalFullAmplitudes[idx1] < 7540) {
            bar = 2;
            color = Arw_color01;
          } else if (globalFullAmplitudes[idx1] >= 7540 && globalFullAmplitudes[idx1] < 10150) {
            bar = 3;
            color = Arw_color02;
          } else if (globalFullAmplitudes[idx1] >= 10150 && globalFullAmplitudes[idx1] < 12470) {
            bar = 4;
            color = Arw_color03;
          } else if (globalFullAmplitudes[idx1] >= 12470 && globalFullAmplitudes[idx1] < 24360) {
            bar = 5;
            color = Arw_color04;
          } else if (globalFullAmplitudes[idx1] >= 24360 && globalFullAmplitudes[idx1] < 42920) {
            bar = 6;
            color = Arw_color05;
          } else if (globalFullAmplitudes[idx1] >= 42920 && globalFullAmplitudes[idx1] < 73370) {
            bar = 7;
            color = Arw_color06;
          } else if (globalFullAmplitudes[idx1] >= 73370 && globalFullAmplitudes[idx1] < 107030) {
            bar = 8;
            color = Arw_color07;
          } else if (globalFullAmplitudes[idx1] >= 107300 && globalFullAmplitudes[idx1] < 319290) {
            bar = 10;
            color = Arw_color08;
          } else if (globalFullAmplitudes[idx1] >= 319290 && globalFullAmplitudes[idx1] < 864200) {
            bar = 20;
            color = Arw_color09;
          } else if (globalFullAmplitudes[idx1] >= 864200 && globalFullAmplitudes[idx1] < 2499800) {
            bar = 30;
            color = Arw_color11;
          } else if (globalFullAmplitudes[idx1] >= 2499800 && globalFullAmplitudes[idx1] < 5771000) {
            bar = 35;
            color = Arw_color13;
          } else if (globalFullAmplitudes[idx1] >= 5771000) {
            bar = 40;
            color = Arw_color15;
          }
          //drawing bars (screen dimentions) or pixels (sprite dimentions) on fft area
          if (idx < 108) {
            if (wf_bar == false) {
              tft.drawFastVLine(125 - idx, 227 - bar, bar, color);  //x bar counted from 124 pixel on screen area
            } else {
              img.drawPixel(107 - idx, 0, color);  //x img counted from 106 pixel down on sprite
            }
          } else if (idx > 108) {
            if (wf_bar == false) {
              tft.drawFastVLine(idx + 17, 227 - bar, bar, color);  //x bar counted from 126 pixel on screen area
            } else {
              img.drawPixel(idx - 1, 0, color);  //x img counted from 108 pixel up on sprite area
            }
          }
        }
        img.scroll(0, 1);
        if (wf_bar == true) {
          img.pushSprite(wf_x, wf_y);
        }
        fftDataReady = false;
      }
      button_Check();  //checking if touch screen was pressed
      oldMs1 = curMs1;
    }
    if ((curMs2 - oldMs2) > delay2) {
      static int pos = 0;
      encoder->tick();  // just call tick() to check the state.
      int newPos = encoder->getPosition();
      if (pos != newPos) {
        int tmp = pos - newPos;
        if (rot_enc == true) {
          tmp = -tmp;
        }
        if (Step_state == true) {
          uint16_t Step_index_old = Step_index;
          tft.setFreeFont(&FreeSans9pt7b);
          tft.setTextDatum(ML_DATUM);
          tft.setTextColor(Bgr_color);
          snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);
          tft.drawString(buf, 150, 165);
          Step_index = Step_index + tmp;
          if (Step_index > 5) {
            Step_index = 0;
          }
          if (Step_index < 0) {
            Step_index = 5;
          }
          tft.setTextColor(But_active);
          snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);
          tft.drawString(buf, 150, 165);
          Show_step(F1, Step_index_old, But_text);
          Show_step(F1, Step_index, But_active);
          tft.setFreeFont(SmallFont);
        } else {
          tft.setTextDatum(ML_DATUM);  // Use top left corner as text coord datum
          tft.setFreeFont(BigFont);
          String F1_str_old = Fstring(F1);
          int tmp = pos - newPos;
          if (rot_enc == true) {
            tmp = -tmp;
          }
          set_Freq(tmp);
          F1_str = Fstring(F1);
          Fstr_compare(F1_str_old, F1_str);
          RfFiltersSet();  //setting bpf and lpf
        }
      }
      pos = newPos;
    }

  } else {  //detection Rx or Tx -> Tx mode
    static int pos = 0;
    if (CwSsb_state == true) {  //Cw mode
      si5351->output_enable(SI5351_CLK0, 0);
      si5351->output_enable(SI5351_CLK1, 0);
      si5351->output_enable(SI5351_CLK2, 0);

      digitalWrite(RxTx_port, HIGH);  //setting HIGH RxTx and Cwk signals
      digitalWrite(Cwk_port, HIGH);
      tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_BLACK);  //
      tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_RED);    //red lamp when TX
      if (UpDn_state == true) {
        if (rit == false) {
          si5351->set_freq_manual(F1 + 80000ULL, pll_tmp, SI5351_CLK2);
        } else {
          si5351->set_freq_manual(Frit + 80000ULL, pll_tmp, SI5351_CLK2);
        }
      } else {
        if (rit == false) {
          si5351->set_freq_manual(F1 - 80000ULL, pll_tmp, SI5351_CLK2);
        } else {
          si5351->set_freq_manual(Frit - 80000ULL, pll_tmp, SI5351_CLK2);
        }
      }
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      tft.setTextColor(But_color);
      if (rit == false) {
        tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Ron", But_x, But_y + 5 * But_sp_y + 10);
      }

      tft.setTextColor(But_text);
      if (swr_pwr == false) {
        tft.drawString("Pwr", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Swr", But_x, But_y + 5 * But_sp_y + 10);
      }
      oldMs1 = millis();
      while ((millis() - oldMs1) < TxRx_delay) {  //checking if still Tx mode
        static int pos = 0;
        if ((forw_started == false) && (forw_state == false)) {
          wire1.beginTransmission(Brg_addr);
          wire1.write(128);
          wire1.endTransmission();
          forw_started = true;
          oldMs3 = millis();
        }
        if ((forw_started == true) && (((millis() - oldMs3) >= 5))) {
          wire1.requestFrom(Brg_addr, 3);
          hiByte = wire1.read();
          loByte = wire1.read();
          cfByte = wire1.read();
          wire1.endTransmission();
          forw = (hiByte << 8) + loByte;
          forw_state = true;
          forw_started = false;
          wire1.beginTransmission(Brg_addr);
          wire1.write(160);
          wire1.endTransmission();
          back_started = true;
          oldMs3 = millis();
        }
        if ((back_started == true) && (((millis() - oldMs3) >= 5))) {
          wire1.requestFrom(Brg_addr, 3);
          hiByte = wire1.read();
          loByte = wire1.read();
          cfByte = wire1.read();
          wire1.endTransmission();
          back = (hiByte << 8) + loByte;
          back_state = true;
        }
        bool pressed = tft.getTouch(&t_x, &t_y);
        if (pressed) {
          tft.setFreeFont(SmallFont);
          tft.setTextDatum(BC_DATUM);
          tft.setFreeFont(SmallFont);
          if ((t_y >= (But_y + 4 * But_sp_y + 20) && t_y <= (But_y + 5 * But_sp_y + 15)) && (t_x >= 250 && t_x <= 319)) {
            if (swr_pwr == false) {
              swr_pwr = true;
              tft.setTextColor(But_color);
              tft.drawString("Pwr", But_x, But_y + 5 * But_sp_y + 10);
              tft.setTextColor(But_text);
              tft.drawString("Swr", But_x, But_y + 5 * But_sp_y + 10);
            } else {
              swr_pwr = false;
              tft.setTextColor(But_color);
              tft.drawString("Swr", But_x, But_y + 5 * But_sp_y + 10);
              tft.setTextColor(But_text);
              tft.drawString("Pwr", But_x, But_y + 5 * But_sp_y + 10);
            }
            delay(250);
          }
        }
        if ((forw_state == true) && (back_state == true)) {  //checking PWR/SWR A/D convertion
          if (millis() - oldMs5 > delay5) {                  //checking convertion time
            if (back > forw) {
              back = forw;
            }
            if (back < forw) {
              float gamma = back / forw;
              swr = (forw + back) / (forw - back);
            } else {
              swr = 20.0;
            }
            pwr = int(0.03262 + forw * (2.761e-3 + forw * 14.6e-6));
            if (swr_pwr == false) {
              Arw_level = map(pwr, 0, 20, 0, 15);  //show power measure
            } else {                               //show swr measure
              if (swr < 1.2) {
                Arw_level = 0;
              } else if (swr > 1.2 && swr <= 1.5) {
                Arw_level = 1;
              } else if (swr > 1.5 && swr <= 1.75) {
                Arw_level = 2;
              } else if (swr > 1.75 && swr <= 2.0) {
                Arw_level = 3;
              } else if (swr > 2.0 && swr <= 2.25) {
                Arw_level = 4;
              } else if (swr > 2.25 && swr <= 2.5) {
                Arw_level = 5;
              } else if (swr > 2.5 && swr <= 2.8) {
                Arw_level = 6;
              } else if (swr > 2.8 && swr <= 3.1) {
                Arw_level = 7;
              } else if (swr > 3.1 && swr <= 3.6) {
                Arw_level = 8;
              } else if (swr > 3.6 && swr <= 4.0) {
                Arw_level = 9;
              } else if (swr > 4.0 && swr <= 5.0) {
                Arw_level = 10;
              } else if (swr > 5.0 && swr <= 7.0) {
                Arw_level = 11;
              } else if (swr > 7.0 && swr <= 9.0) {
                Arw_level = 12;
              } else if (swr > 9.0 && swr <= 11.0) {
                Arw_level = 13;
              } else if (swr > 11.0 && swr <= 15.0) {
                Arw_level = 14;
              } else if (swr > 15.0) {
                Arw_level = 15;
              }
            }
            //char buf[40];
            //sprintf(buf,"Power = %d , SWR = %s", pwr,swr);
            //Serial.println(swr);
            Meter(Arw_level_old, Arw_level);
            Arw_level_old = Arw_level;
            forw_state = false;
            back_state = false;
            forw_started = false;
            back_started = false;
            oldMs5 = millis();
          }
        }
        buttonFirst = buttonPressed();  //readout button state -> KEY. PTT, DASH, DOT
        if (buttonFirst == 1) {
          oldMs1 = millis();             //zeroing cw count due to pressed key
          digitalWrite(Cwk_port, HIGH);  //
          analogWrite(Cwt_port, 127);
          si5351->output_enable(SI5351_CLK2, 1);
        } else if (buttonFirst == 2) {
          oldMs1 = millis();
          oldMs2 = oldMs1;
          while (millis() - oldMs2 < El_key_time[El_key_speed]) {  //generating dot
            digitalWrite(Cwk_port, HIGH);                          //
            analogWrite(Cwt_port, 127);
            si5351->output_enable(SI5351_CLK2, 1);
          }
          oldMs1 = millis();
          oldMs2 = oldMs1;
          while (millis() - oldMs2 < El_key_time[El_key_speed]) {  //generating dot space
            digitalWrite(Cwk_port, LOW);                           //
            analogWrite(Cwt_port, 0);
            encoder->tick();  // just call tick() to check the state, sppeed change during keing
            int newPos = encoder->getPosition();
            if (pos != newPos) {
              tft.setTextDatum(BC_DATUM);
              tft.setFreeFont(&FreeSans9pt7b);
              tft.setTextColor(TFT_BLACK);
              tft.drawString(String(El_key_speed + 5) + "G", Cws_x, Cws_y);
              int tmp = pos - newPos;
              if (rot_enc == true) {
                tmp = -tmp;
              }
              El_key_speed = tmp + El_key_speed;
              if (El_key_speed < 0) {
                El_key_speed = 0;
              }
              if (El_key_speed > 20) {
                El_key_speed = 20;
              }
              tft.setTextColor(But_text);
              tft.drawString(String(El_key_speed + 5) + "G", Cws_x, Cws_y);
              pos = newPos;
            }
          }
        } else if (buttonFirst == 3) {
          oldMs1 = millis();
          oldMs2 = oldMs1;
          while (millis() - oldMs2 < 3 * El_key_time[El_key_speed]) {  //generating dash
            digitalWrite(Cwk_port, HIGH);                              //
            analogWrite(Cwt_port, 127);
            si5351->output_enable(SI5351_CLK2, 1);
          }
          oldMs1 = millis();
          oldMs2 = oldMs1;
          while (millis() - oldMs2 < El_key_time[El_key_speed]) {  //generating dot space
            digitalWrite(Cwk_port, LOW);                           //
            analogWrite(Cwt_port, 0);
          }
        } else {
          digitalWrite(Cwk_port, LOW);
          analogWrite(Cwt_port, 0);
        }
      }
      digitalWrite(RxTx_port, LOW);                          //ending TX in cw mode
      tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_GREEN);  //green lamp whet RX
      if (UpDn_state == true) {
        if (rit == false) {
          si5351->set_freq_manual(F1 - 80000ULL, pll_tmp, SI5351_CLK2);
        } else {
          si5351->set_freq_manual(Frit - 80000ULL, pll_tmp, SI5351_CLK2);
        }
      } else {
        if (rit == false) {
          si5351->set_freq_manual(F1 + 80000ULL, pll_tmp, SI5351_CLK2);
        } else {
          si5351->set_freq_manual(Frit + 80000ULL, pll_tmp, SI5351_CLK2);
        }
      }
      si5351->output_enable(SI5351_CLK0, 1);
      if (het_source == 0) {
        si5351->output_enable(SI5351_CLK1, 1);
      }
      si5351->output_enable(SI5351_CLK2, 0);
      wire1.beginTransmission(Att_addr);
      wire1.write(16);
      wire1.endTransmission();
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      tft.setTextColor(But_color);
      if (swr_pwr == false) {
        tft.drawString("Pwr", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Swr", But_x, But_y + 5 * But_sp_y + 10);
      }
      tft.setTextColor(But_text);
      if (rit == false) {
        tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Ron", But_x, But_y + 5 * But_sp_y + 10);
      }
      rxtx_checked = false;
      oldMs4 = millis();
    } else {  //ssb Tx mode
      if (rit == true) {
        Ftmp = F1;
        F1 = Frit;
        set_Freq(0);
      }
      tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_RED);
      analogWrite(Cwt_port, 0);
      digitalWrite(RxTx_port, HIGH);  //setting HIGH RxTx and Cwk signals
      digitalWrite(Cwk_port, HIGH);
      int Filter_index_old;
      if (Filter_index != 1) {            //if filter is different than 2400
        Filter_index_old = Filter_index;  //save Rx filter index
        Filter_index = 1;
        isFilterChanged = 1;  //forcing setting Tx filter as 24
      }
      buttonFirst = buttonPressed();
      while (buttonFirst < 3 and buttonFirst >= 0) {  //Tx mode when PTT pushed
        buttonFirst = buttonPressed();
      }
      if (Filter_index_old != 1) {  //return to previous filter state
        Filter_index = Filter_index_old;
        isFilterChanged = 1;  //forcing setting Rx filter as previous if different than 2400
      }
      digitalWrite(RxTx_port, LOW);  //setting HIGH RxTx and Cwk signals
      digitalWrite(Cwk_port, LOW);
      tft.fillCircle(RxTx_led_x, RxTx_led_y, 8, TFT_GREEN);  //green lamp whet RX
      wire1.beginTransmission(Att_addr);
      wire1.write(16);
      wire1.endTransmission();
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      tft.setTextColor(But_color);
      if (swr_pwr == false) {
        tft.drawString("Pwr", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Swr", But_x, But_y + 5 * But_sp_y + 10);
      }
      tft.setTextColor(But_text);
      if (rit == false) {
        tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
      } else {
        tft.drawString("Ron", But_x, But_y + 5 * But_sp_y + 10);
      }
      rxtx_checked = false;
      if (rit == true) {
        F1 = Ftmp;
        set_Freq(0);
      }
      oldMs4 = millis();
    }
  }
}


int buttonPressed() {
  int button_nr;
  int button_value = analogRead(But2s);  //readout button state
  if (button_value < 3622) {             //checking if button pressed
    if (button_value < 3622 && button_value >= 2825) {
      button_nr = 6;  //button F1
    } else if (button_value < 2825 && button_value >= 2160) {
      button_nr = 5;  //button F2
    } else if (button_value < 2160 && button_value >= 1605) {
      button_nr = 4;  //button F3
    } else if (button_value < 1605 && button_value >= 1035) {
      button_nr = 3;  //button dash
    } else if (button_value < 1035 && button_value >= 460) {
      button_nr = 2;  //button dot
    } else if (button_value < 460) {
      button_nr = 1;  //button key/ptt
    }
  } else {
    button_nr = 7;  // no button pressed
  }
  return button_nr;  //return number pressed button
}


//core 0 definition
void Task0code(void *pvParameters) {
  //uint8_t loopCounter = 0;
  for (;;) {
    size_t bytes = copier.copy();
    if (isFilterChanged) {
      Filter<float> *fHilbert = nullptr;
      Filter<float> *fDelay = nullptr;
      if (Filter_index == 0) {
        fHilbert = &filter0_hilbert;
        fDelay = &filter0_delay;
      } else if (Filter_index == 1) {
        fHilbert = &filter1_hilbert;
        fDelay = &filter1_delay;
      } else if (Filter_index == 2) {
        fHilbert = &filter2_hilbert;
        fDelay = &filter2_delay;
      }
      if (fHilbert && fDelay) {
        if (UpDn_state == true) {
          inFiltered.setFilter(0, fHilbert);
          inFiltered.setFilter(1, fDelay);
        } else {
          inFiltered.setFilter(1, fHilbert);
          inFiltered.setFilter(0, fDelay);
        }
      }
      isFilterChanged = false;
    }
    //static int count = 0;
    //if (count++ % 25 == 0) Serial.println(volumeMeter.volume()); //or do something else
    //if (bytes == 0 || ++loopCounter >= 50) {
    if (bytes == 0) {
      //loopCounter = 0;
      vTaskDelay(1);
    }
  }
}


//drawing Walet on the start screen
void intro() {
  tft.fillScreen(TFT_BLUE);
  tft.pushImage(89, 5, 142, 200, walet0);
  delay(200);
  tft.setTextDatum(ML_DATUM);  // Use middle left corner as text coord datum
  tft.setFreeFont(BigFont);
  tft.setTextColor(TFT_YELLOW);  // Set the font colour
  tft.drawString(version, 89, 220);
  delay(2000);
}


//Setup definitions: call sign, Si5351 correction, cw delay etc.
void Settings() {
  Setup_state = true;
  si5351->output_enable(SI5351_CLK0, 0);
  si5351->output_enable(SI5351_CLK2, 1);
  F1 = 500000000ULL;
  set_Freq(0);
  si5351->set_freq_manual(2 * F1, pll_tmp, SI5351_CLK2);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_YELLOW);
  tft.setTextDatum(C_BASELINE);
  tft.setFreeFont(SmallFont);
  bool saved = false;
  digitalWrite(RxTx_port, HIGH);                                                       //output reference signal to RF port
  Save.initButton(&tft, 275, 220, 85, 30, TFT_WHITE, But_color, But_text, "SAVE", 1);  //&tft, x, y, w, h, outline, fill, text
  Save.drawButton();

  tft.setFreeFont(BigFont);
  Plus.initButton(&tft, 297, 175, 37, 37, TFT_WHITE, But_color, But_text, "+", 1);  //&tft, x, y, w, h, outline, fill, text
  Plus.drawButton();

  Minus.initButton(&tft, 250, 175, 37, 37, TFT_WHITE, But_color, But_text, "-", 1);  //&tft, x, y, w, h, outline, fill, text
  Minus.drawButton();
  tft.setFreeFont(SmallFont);
  Corre.initButton(&tft, 43, 20, 85, 37, TFT_WHITE, TFT_MAGENTA, But_text, "Correct", 1);  //&tft, x, y, w, h, outline, fill, text
  Corre.drawButton();
  tft.fillRoundRect(95, 3, 100, 37, 5, TFT_DARKGREY);
  tft.setTextColor(TFT_YELLOW);
  tft.drawString(String(Corr), 145, 28);
  int setItem = 1;
  int setItemold = setItem;

  Call.initButton(&tft, 43, 62, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "Call Sgn", 1);  //&tft, x, y, w, h, outline, fill, text
  Call.drawButton();
  tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
  tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
  tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
  tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
  tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
  tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
  int digit_pos = 5;
  tft.setFreeFont(BigFont);
  int cslength = 7;
  char csarray[cslength];
  callsign.toCharArray(csarray, cslength);
  for (int tmp = 0; tmp < cslength; tmp++) {
    tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
  }
  if (rot_enc == false) {
    tft.pushImage(13, 138, 60, 61, en_r);  //drawing encoder icon depending of state
  } else {
    tft.pushImage(13, 138, 60, 61, en_l);
  }

  if (het_source == false) {
    tft.pushImage(90, 138, 60, 60, hetx1);  //drawing het source icon (direct or by IC)
  } else {
    tft.pushImage(90, 138, 60, 60, hetx2);
  }

  tft.setFreeFont(SmallFont);
  Cwdelay.initButton(&tft, 43, 104, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "CW delay", 1);  //&tft, x, y, w, h, outline, fill, text
  Cwdelay.drawButton();
  tft.fillRoundRect(95, 85, 100, 37, 5, TFT_DARKGREY);
  tft.drawString(String(TxRx_delay), 143, 110);
  delay(500);  //delay to avoid save after run setup
  int count_step = 1;
  int count_tens = 0;
  uint16_t t_x = 0, t_y = 0;
  while (saved == false) {
    bool pressed = tft.getTouch(&t_x, &t_y);
    if (pressed) {
      if (t_x < 73 && t_y > 138 && t_y < 198) {
        if (rot_enc == true) {
          rot_enc = false;
          tft.pushImage(13, 138, 60, 61, en_r);
        } else {
          rot_enc = true;
          tft.pushImage(13, 138, 60, 61, en_l);
        }
      }
      if (t_x > 73 && t_x < 154 && t_y > 138 && t_y < 198) {
        if (het_source == true) {
          het_source = false;
          tft.pushImage(90, 138, 60, 60, hetx1);
        } else {
          het_source = true;
          tft.pushImage(90, 138, 60, 60, hetx2);
        }
      }
      if (t_y < 40 && t_x < 65) {
        Corre.initButton(&tft, 43, 20, 85, 37, TFT_WHITE, TFT_MAGENTA, But_text, "Correct", 1);  //&tft, x, y, w, h, outline, fill, text
        Corre.drawButton();
        Call.initButton(&tft, 43, 62, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "Call Sgn", 1);  //&tft, x, y, w, h, outline, fill, text
        Call.drawButton();
        Cwdelay.initButton(&tft, 43, 104, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "CW delay", 1);  //&tft, x, y, w, h, outline, fill, text
        Cwdelay.drawButton();
        setItem = 1;
      }
      if (t_y > 45 && t_y < 80 && t_x < 65) {
        Corre.initButton(&tft, 43, 20, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "Correct", 1);  //&tft, x, y, w, h, outline, fill, text
        Corre.drawButton();
        Call.initButton(&tft, 43, 62, 85, 37, TFT_WHITE, TFT_MAGENTA, But_text, "Call Sgn", 1);  //&tft, x, y, w, h, outline, fill, text
        Call.drawButton();
        Cwdelay.initButton(&tft, 43, 104, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "CW delay", 1);  //&tft, x, y, w, h, outline, fill, text
        Cwdelay.drawButton();
        setItem = 2;
        while (setItem == 2) {
          char letter;
          int asciivalue;
          tft.setFreeFont(BigFont);
          bool pressed = tft.getTouch(&t_x, &t_y);
          if (pressed) {
            if ((t_x > 95 && t_x < 130) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_MAGENTA);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              digit_pos = 0;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 132 && t_x < 167) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_MAGENTA);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              digit_pos = 1;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 169 && t_x < 204) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_MAGENTA);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              digit_pos = 2;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 206 && t_x < 241) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_MAGENTA);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              digit_pos = 3;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 243 && t_x < 278) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_MAGENTA);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              digit_pos = 4;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar(csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 280 && t_x < 315) && (t_y > 44 && t_y < 81)) {
              tft.fillRoundRect(95, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 37, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 74, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 111, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 148, 44, 35, 37, 5, TFT_DARKGREY);
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_MAGENTA);
              digit_pos = 5;
              letter = csarray[digit_pos];
              asciivalue = (char)letter;
              for (int tmp = 0; tmp < cslength; tmp++) {
                tft.drawChar((char)csarray[tmp], 104 + tmp * 37, 70);
              }
            }
            if ((t_x > 230 && t_x < 270) && (t_y > 155 && t_y < 195)) {  //minus
              tft.setTextColor(TFT_MAGENTA);
              tft.drawChar(csarray[digit_pos], 104 + digit_pos * 37, 70);
              asciivalue = asciivalue - 1;
              if (asciivalue < 65 && asciivalue > 57) {
                asciivalue = 57;
              }
              if (asciivalue < 48) {
                asciivalue = 32;
              }
              tft.setTextColor(TFT_YELLOW);
              csarray[digit_pos] = asciivalue;
              tft.drawChar(csarray[digit_pos], 104 + digit_pos * 37, 70);
            }
            if ((t_x > 275 && t_x < 320) && (t_y > 155 && t_y < 195)) {  //plus
              tft.setTextColor(TFT_MAGENTA);
              tft.drawChar(csarray[digit_pos], 104 + digit_pos * 37, 70);
              asciivalue = asciivalue + 1;
              if (asciivalue > 32 && asciivalue < 48) {
                asciivalue = 48;
              }
              if (asciivalue > 57 && asciivalue < 65) {
                asciivalue = 65;
              }
              if (asciivalue > 90) {
                asciivalue = 90;
              }
              tft.setTextColor(TFT_YELLOW);
              csarray[digit_pos] = (char)asciivalue;
              tft.drawChar(csarray[digit_pos], 104 + digit_pos * 37, 70);
            }
            if ((t_y < 40 && t_x < 65) || (t_y > 87 && t_y < 120 && t_x < 65)) {
              tft.fillRoundRect(95 + 185, 44, 35, 37, 5, TFT_DARKGREY);
              tft.setTextColor(TFT_YELLOW);
              tft.drawChar(csarray[digit_pos], 104 + digit_pos * 37, 70);
              setItem = 0;
              tft.setFreeFont(SmallFont);
            }
            delay(250);
          }
        }
      }
      if (t_y > 87 && t_y < 120 && t_x < 65) {
        Corre.initButton(&tft, 43, 20, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "Correct", 1);  //&tft, x, y, w, h, outline, fill, text
        Corre.drawButton();
        Call.initButton(&tft, 43, 62, 85, 37, TFT_WHITE, TFT_DARKGREY, But_text, "Call Sgn", 1);  //&tft, x, y, w, h, outline, fill, text
        Call.drawButton();
        Cwdelay.initButton(&tft, 43, 104, 85, 37, TFT_WHITE, TFT_MAGENTA, But_text, "CW delay", 1);  //&tft, x, y, w, h, outline, fill, text
        Cwdelay.drawButton();
        setItem = 3;
      }
      if ((t_x > 230 && t_x < 270) && (t_y > 155 && t_y < 195)) {  //minus
        if (setItem == 1) {
          tft.setTextColor(TFT_DARKGREY);
          tft.drawString(String(Corr), 145, 28);
          Corr = Corr - count_step;
          si5351->set_correction(Corr, SI5351_PLL_INPUT_XO);
          set_Freq(0);
          si5351->set_freq_manual(2 * F1, pll_tmp, SI5351_CLK2);
          tft.setTextColor(TFT_YELLOW);
          tft.drawString(String(Corr), 145, 28);
        }
        if (setItem == 3) {
          tft.setTextColor(TFT_DARKGREY);
          tft.drawString(String(TxRx_delay), 143, 110);
          TxRx_delay = TxRx_delay - count_step;
          if (TxRx_delay < 10) {
            TxRx_delay = 10;
          }
          tft.setTextColor(TFT_YELLOW);
          tft.drawString(String(TxRx_delay), 143, 110);
        }
        count_tens = count_tens + 1;
        if (count_tens >= 10) {
          count_step = count_step * 10;
          if (count_step > 1000) {
            count_step = 1000;
          }
          count_tens = 0;
        }
      }
      if ((t_x > 275 && t_x < 320) && (t_y > 155 && t_y < 195)) {
        if (setItem == 1) {
          tft.setTextColor(TFT_DARKGREY);
          tft.drawString(String(Corr), 145, 28);
          Corr = Corr + count_step;
          si5351->set_correction(Corr, SI5351_PLL_INPUT_XO);
          set_Freq(0);
          si5351->set_freq_manual(2 * F1, pll_tmp, SI5351_CLK2);
          tft.setTextColor(TFT_YELLOW);
          tft.drawString(String(Corr), 145, 28);
        }
        if (setItem == 3) {
          tft.setTextColor(TFT_DARKGREY);
          tft.drawString(String(TxRx_delay), 143, 110);
          TxRx_delay = TxRx_delay + count_step;
          if (TxRx_delay > 2000) {
            TxRx_delay = 2000;
          }
          tft.setTextColor(TFT_YELLOW);
          tft.drawString(String(TxRx_delay), 143, 110);
        }
        count_tens = count_tens + 1;
        if (count_tens >= 10) {
          count_step = count_step * 10;
          if (count_step > 1000) {
            count_step = 1000;
          }
          count_tens = 0;
        }
      }
      if ((t_x > 233 && t_x < 318) && (t_y > 205 && t_y < 235)) {
        //writing data to EEPROM
        callsign = csarray[0] + csarray[1] + csarray[2] + csarray[3] + csarray[4] + csarray[5];
        for (int tmp = 0; tmp < 6; tmp++) {
          int tmp1 = (char)csarray[tmp];
          EEPROM.write(tmp, tmp1);
        }
        if (Corr < 0) {
          EEPROM.write(7, 1);
          Corr = -Corr;
        } else {
          EEPROM.write(7, 0);
        }
        EEPROM.write(8, floor(Corr / 255));
        EEPROM.write(9, Corr - 255 * floor(Corr / 255));
        EEPROM.write(10, floor(TxRx_delay / 255));
        EEPROM.write(11, TxRx_delay - 255 * floor(TxRx_delay / 255));
        EEPROM.write(12, rot_enc);
        EEPROM.write(13, het_source);
        EEPROM.commit();
        Save.initButton(&tft, 275, 220, 85, 30, TFT_WHITE, TFT_MAGENTA, But_text, "SAVE", 1);  //&tft, x, y, w, h, outline, fill, text
        Save.drawButton();
        delay(1000);
        resetFunc();
      }
    } else {
      count_step = 1;
      count_tens = 0;
    }
    delay(250);
  }
}


//movement of the meter needle -> 16 positions
void Meter(int old, int cur) {
  switch (old) {
    case 0:
      tft.pushImage(x_of + 1, y_of + 35, 32, 72, g00e);
      break;
    case 1:
      tft.pushImage(x_of + 16, y_of + 29, 27, 74, g01e);
      break;
    case 2:
      tft.pushImage(x_of + 30, y_of + 24, 26, 75, g02e);
      break;
    case 3:
      tft.pushImage(x_of + 47, y_of + 20, 20, 75, g03e);
      break;
    case 4:
      tft.pushImage(x_of + 62, y_of + 17, 17, 76, g04e);
      break;
    case 5:
      tft.pushImage(x_of + 83, y_of + 12, 9, 78, g05e);
      break;
    case 6:
      tft.pushImage(x_of + 99, y_of + 12, 6, 77, g06e);
      break;
    case 7:
      tft.pushImage(x_of + 115, y_of + 12, 3, 77, g07e);
      break;
    case 8:
      tft.pushImage(x_of + 128, y_of + 12, 6, 78, g08e);
      break;
    case 9:
      tft.pushImage(x_of + 139, y_of + 14, 11, 78, g09e);
      break;
    case 10:
      tft.pushImage(x_of + 151, y_of + 17, 15, 77, g10e);
      break;
    case 11:
      tft.pushImage(x_of + 163, y_of + 20, 20, 77, g11e);
      break;
    case 12:
      tft.pushImage(x_of + 174, y_of + 24, 24, 76, g12e);
      break;
    case 13:
      tft.pushImage(x_of + 186, y_of + 29, 27, 75, g13e);
      break;
    case 14:
      tft.pushImage(x_of + 196, y_of + 34, 31, 74, g14e);
      break;
    case 15:
      tft.pushImage(x_of + 207, y_of + 34, 31, 74, g15e);
      break;
  }
  switch (cur) {
    case 0:
      tft.pushImage(x_of + 1, y_of + 35, 32, 72, g00f);
      break;
    case 1:
      tft.pushImage(x_of + 16, y_of + 29, 27, 74, g01f);
      break;
    case 2:
      tft.pushImage(x_of + 30, y_of + 24, 26, 75, g02f);
      break;
    case 3:
      tft.pushImage(x_of + 47, y_of + 20, 20, 75, g03f);
      break;
    case 4:
      tft.pushImage(x_of + 62, y_of + 17, 17, 76, g04f);
      break;
    case 5:
      tft.pushImage(x_of + 83, y_of + 12, 9, 78, g05f);
      break;
    case 6:
      tft.pushImage(x_of + 99, y_of + 12, 6, 77, g06f);
      break;
    case 7:
      tft.pushImage(x_of + 115, y_of + 12, 3, 77, g07f);
      break;
    case 8:
      tft.pushImage(x_of + 128, y_of + 12, 6, 78, g08f);
      break;
    case 9:
      tft.pushImage(x_of + 139, y_of + 14, 11, 78, g09f);
      break;
    case 10:
      tft.pushImage(x_of + 151, y_of + 17, 15, 77, g10f);
      break;
    case 11:
      tft.pushImage(x_of + 163, y_of + 20, 20, 77, g11f);
      break;
    case 12:
      tft.pushImage(x_of + 174, y_of + 24, 24, 76, g12f);
      break;
    case 13:
      tft.pushImage(x_of + 186, y_of + 29, 27, 75, g13f);
      break;
    case 14:
      tft.pushImage(x_of + 196, y_of + 34, 31, 74, g14f);
      break;
    case 15:
      tft.pushImage(x_of + 207, y_of + 34, 31, 74, g15f);
      break;
  }
  m_digit_old = m_digit;
}


//saving the frequency for each band
void Band_Freq(int index) {
  tft.setFreeFont(SmallFont);
  //String tmp = Fstring(F1);
  Fstrtmp = Fstring(F1);
  if (index == 0) {
    if (ch_band_dir == false) {
      if (isFirst == false) {
        F28 = F1;
      }
    } else {
      F07 = F1;
    }
    F1 = F03;
  } else if (index == 1) {
    //F1 = 700000000UL;
    if (ch_band_dir == false) {
      F03 = F1;
    } else {
      F10 = F1;
    }
    F1 = F07;
  } else if (index == 2) {
    //F1 = 1010000000UL;
    if (ch_band_dir == false) {
      F07 = F1;
    } else {
      F14 = F1;
    }
    F1 = F10;
  } else if (index == 3) {
    //F1 = 1400000000UL;
    if (ch_band_dir == false) {
      F10 = F1;
    } else {
      F18 = F1;
    }
    F1 = F14;
  } else if (index == 4) {
    //F1 = 1806800000UL;
    if (ch_band_dir == false) {
      F14 = F1;
    } else {
      F21 = F1;
    }
    F1 = F18;
  } else if (index == 5) {
    //F1 = 2100000000UL;
    if (ch_band_dir == false) {
      F18 = F1;
    } else {
      F24 = F1;
    }
    F1 = F21;
  } else if (index == 6) {
    //F1 = 2489000000UL;
    if (ch_band_dir == false) {
      F21 = F1;
    } else {
      F28 = F1;
    }
    F1 = F24;
  } else if (index == 7) {
    //F1 = 2800000000UL;
    if (ch_band_dir == false) {
      F24 = F1;
    } else {
      F03 = F1;
    }
    F1 = F28;
    isFirst == false;
  }
  if (F1 >= 1000000000UL) {
    if (UpDn_state == false) {  //change UpDn button from DN to UP
      tft.setTextColor(But_color);
      tft.setTextDatum(BC_DATUM);
      tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
      tft.setTextColor(But_text);
      tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
      UpDn_state = true;
      isFilterChanged = true;  //force eventually change band side
    }
  } else {
    if (UpDn_state == true) {  //change UpDn button from UP to DN
      tft.setTextDatum(BC_DATUM);
      tft.setTextColor(But_color);
      tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
      tft.setTextColor(But_text);
      tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
      UpDn_state = false;
      isFilterChanged = true;  //force eventually change band side
    }
  }
  F1_str = Fstring(F1);
  Fstr_compare(Fstrtmp, F1_str);
  set_Freq(0);
}

//setting the RF BPF and LPF filters on the hb and hc boards
void RfFiltersSet() {
  wire1.beginTransmission(Lpf_addr);  //Initial setting for Lpf
  if (F1 < 400000000UL) {
    wire1.write(0x01);  // 0xFE 1 - P0 (4MHz) = HIGH, 2 - P1 (8MHz) = HIGH, 4 - P2 (16MHz), 8 - P3 (32MHz) = HIG
  } else if (F1 >= 400000000UL && F1 < 800000000UL) {
    wire1.write(0x02);  // 0xFD 1 - P0 (4MHz) = HIGH, 2 - P1 (8MHz) = HIGH, 4 - P2 (16MHz), 8 - P3 (32MHz) = HIGH
  } else if (F1 >= 800000000UL && F1 < 1600000000UL) {
    wire1.write(0x04);  // 0xFB 1 - P0 (4MHz) = HIGH, 2 - P1 (8MHz) = HIGH, 4 - P2 (16MHz), 8 - P3 (32MHz) = HIGH
  } else if (F1 >= 1600000000UL) {
    wire1.write(0x08);  // 0xF7 1 - P0 (4MHz) = HIGH, 2 - P1 (8MHz) = HIGH, 4 - P2 (16MHz), 8 - P3 (32MHz) = HIGH
  }
  wire1.endTransmission();
  wire1.beginTransmission(Bpf_addr);  //Initial setting for Bpf
  if (F1 < 400000000UL) {
    wire1.write(0x01);  //0xFE  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 0;
  } else if (F1 >= 400000000UL && F1 < 800000000UL) {
    wire1.write(0x02);  //0xFD  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 1;
  } else if (F1 >= 800000000UL && F1 < 1200000000UL) {
    wire1.write(0x04);  //0xFB  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 2;
  } else if (F1 >= 1200000000UL && F1 < 1600000000UL) {
    wire1.write(0x08);  //0xF7  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 3;
  } else if (F1 >= 1600000000UL && F1 < 2000000000UL) {
    wire1.write(0x10);  //0xEF  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 4;
  } else if (F1 >= 2000000000UL && F1 < 2200000000UL) {
    wire1.write(0x20);  //0xDF  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 5;
  } else if (F1 >= 2200000000UL && F1 < 2600000000UL) {
    wire1.write(0x40);  //0xBF  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 6;
  } else if (F1 >= 2600000000UL) {
    wire1.write(0x80);  //0x7F  1 - P0 (3.5MHz) = HIGH, 2 - P1 (7MHz) = HIGH, .... 128 - P7 (28MHz) = HIGH
    Band_index = 7;
  }
  wire1.endTransmission();
  if (Band_index_old != Band_index) {
    tft.setFreeFont(SmallFont);
    tft.setTextDatum(BC_DATUM);
    tft.setTextColor(But_color);
    tft.drawString(Band_txt[Band_index_old], But_x, But_y + 10);
    tft.setTextColor(But_text);
    tft.drawString(Band_txt[Band_index], But_x, But_y + 10);
    Band_index_old = Band_index;
  }
}


//visualization and modification of the selected tuning step
void Show_step(long long F, uint16_t Step_index, uint16_t color) {
  tft.setTextDatum(ML_DATUM);  // Use top left corner as text coord datum
  tft.setFreeFont(BigFont);
  tft.setTextColor(color);
  String Fstr = Fstring(F);
  String F_char;
  int pos;
  if (Step_index >= 0 | Step_index <= 1) {
    F_char = Fstr.substring(8 - Step_index, 9 - Step_index);
    pos = 10 + (8 - Step_index) * 21;
  }
  if (Step_index >= 2 && Step_index <= 4) {
    F_char = Fstr.substring(7 - Step_index, 8 - Step_index);
    pos = 10 + (7 - Step_index) * 21;
  }
  if (Step_index == 5) {
    F_char = Fstr.substring(6 - Step_index, 7 - Step_index);
    pos = 31;
  }
  tft.setTextColor(color);
  tft.drawString(F_char, pos, 140);
}


//changing the frequency F0 and F1
void Fstr_compare(String Str_old, String Str_new) {
  for (uint16_t i = 0; i < 9; i++) {
    if (Str_new != Str_old) {
      tft.setTextDatum(ML_DATUM);  // Use top left corner as text coord datum
      tft.setFreeFont(BigFont);
      tft.setTextColor(Bgr_color);
      tft.drawString(Str_old.substring(i, i + 1), 10 + i * 21, 140);
      if ((i == 1 && Step_index == 5) | ((i == 3 && Step_index == 4) | (i == 4 && Step_index == 3)) | (i == 5 && Step_index == 2) | (i == 7 && Step_index == 1) | (i == 8 && Step_index == 0)) {
        tft.setTextColor(But_normal);
      } else {
        tft.setTextColor(But_text);
      }
      tft.drawString(Str_new.substring(i, i + 1), 10 + i * 21, 140);
    }
  }
}


//changing the frequency value to a string
const char *Fstring(long long F) {
  long long f_hz = F / 100;        // Obcięcie 2 ostatnich cyfr (np. 715000000 -> 7150000)
  int mhz = f_hz / 1000000;        // MHz: 1 lub 2 cyfry (np. 7 lub 14)
  int khz = (f_hz / 1000) % 1000;  // kHz: 3 cyfry (np. 150)
  int hz = f_hz % 1000;            // Hz:  3 cyfry (np. 000)
  snprintf(freqBuf, sizeof(freqBuf), "%2d.%03d.%03d", mhz, khz, hz);
  return freqBuf;
}


//checking for and responding to an on-screen button press
void button_Check() {
  //uint16_t t_x = 0, t_y = 0;  // To store the touch coordinates
  bool pressed = tft.getTouch(&t_x, &t_y);
  if (pressed) {
    if ((t_y >= 130 && t_y <= 170) && (t_x >= 5 && t_x <= 160)) {
      if (Step_state == false) {     //Checking if swap F1/F2 or change frequency step
        tft.setTextDatum(ML_DATUM);  // Use top left corner as text coord datum
        tft.setFreeFont(BigFont);
        tft.setTextColor(TFT_BLACK);  // Set the font colour
        F1_str = Fstring(F1);
        String tmp = F1_str;
        tft.drawString(tmp, 10, 140);
        tft.setTextColor(But_text);
        F2_str = Fstring(F2);
        tmp = F2_str;
        tft.drawString(tmp, 10, 140);
        Show_step(F2, Step_index, But_normal);
        tft.setFreeFont(SmallFont);
        tft.setTextDatum(ML_DATUM);
        tft.setTextColor(Bgr_color);
        F2_str = Fstring(F2);
        tmp = "F2 " + F2_str;
        tft.drawString(tmp, 10, 165);
        tft.setTextColor(But_text);
        F1_str = Fstring(F1);
        tmp = "F2 " + F1_str;
        tft.drawString(tmp, 10, 165);
        long long tmp3 = F1;
        F1 = F2;
        F2 = tmp3;
        tft.setTextDatum(BC_DATUM);
        if (F1 >= 1000000000UL) {
          if (UpDn_state == false) {  //change UpDn button from DN to UP
            tft.setTextColor(But_color);
            tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
            tft.setTextColor(But_text);
            tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
            UpDn_state = true;
            isFilterChanged = true;
          }
        } else {
          if (UpDn_state == false) {  //change UpDn button from UP to DN
            tft.setTextColor(But_color);
            tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
            tft.setTextColor(But_text);
            tft.setTextDatum(BC_DATUM);
            tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
            UpDn_state = false;
            isFilterChanged = true;
          }
        }
        set_Freq(0);
        RfFiltersSet();
      } else {
        tft.setTextDatum(ML_DATUM);
        tft.setTextColor(But_normal);
        snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);
        tft.drawString(buf, 150, 165);
        Show_step(F1, Step_index, But_normal);
        Step_state = false;
      }
    }
    if ((t_y >= 0 && t_y <= 25) && (t_x >= 250 && t_x <= 300)) {  //change band up only
      ch_band_dir = false;
      Band_index = Band_index + 1;
      if (Band_index > 7) {
        Band_index = 0;
      }
      Band_Freq(Band_index);  //change and setting start band freq
      RfFiltersSet();
    }
    if ((t_y >= (But_y + 20) && t_y <= (But_y + But_sp_y + 15)) && (t_x >= 250 && t_x <= 300)) {
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      if (CwSsb_state == true) {
        tft.setTextColor(But_color);
        tft.drawString("CW", But_x, But_y + But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("SSB", But_x, But_y + But_sp_y + 10);
        CwSsb_state = false;
      } else {
        tft.setTextColor(But_color);
        tft.drawString("SSB", But_x, But_y + But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("CW", But_x, But_y + But_sp_y + 10);
        CwSsb_state = true;
      }
    }
    if ((t_y >= (But_y + But_sp_y + 20) && t_y <= (But_y + 2 * But_sp_y + 15)) && (t_x >= 250 && t_x <= 319)) {
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      if (UpDn_state == true) {
        tft.setTextColor(But_color);
        tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
        UpDn_state = false;
        isFilterChanged = true;
      } else {
        tft.setTextColor(But_color);
        tft.drawString("DN", But_x, But_y + 2 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("UP", But_x, But_y + 2 * But_sp_y + 10);
        UpDn_state = true;
        isFilterChanged = true;
      }
      set_Freq(0);
    }
    if ((t_y >= (But_y + 2 * But_sp_y + 20) && t_y <= (But_y + 3 * But_sp_y + 15)) && (t_x >= 250 && t_x <= 319)) {
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      tft.setTextColor(TFT_MAGENTA);
      tft.drawString("F2=F1", But_x, But_y + 3 * But_sp_y + 10);
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(TFT_MAGENTA);
      F2_str = Fstring(F2);
      String tmp = "F2 " + F2_str;
      tft.drawString(tmp, 10, 165);
      delay(250);
      tft.setTextColor(Bgr_color);
      tft.drawString(tmp, 10, 165);
      F2 = F1;
      F2_str = Fstring(F2);
      tmp = "F2 " + F2_str;
      tft.setTextColor(But_text);
      tft.drawString(tmp, 10, 165);
      tft.setTextDatum(BC_DATUM);
      tft.drawString("F2=F1", But_x, But_y + 3 * But_sp_y + 10);
    }
    if ((t_y >= (But_y + 3 * But_sp_y + 20) && t_y <= (But_y + 4 * But_sp_y + 15)) && (t_x >= 250 && t_x <= 319)) {
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      if (Filter_index == 0) {
        tft.setTextColor(But_color);
        tft.drawString("3.6k", But_x, But_y + 4 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("2.4k", But_x, But_y + 4 * But_sp_y + 10);
        isFilterChanged = true;
        Filter_index = 1;
      } else if (Filter_index == 1) {
        tft.setTextColor(But_color);
        tft.drawString("2.4k", But_x, But_y + 4 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("0.8k", But_x, But_y + 4 * But_sp_y + 10);
        isFilterChanged = true;
        Filter_index = 2;
      } else if (Filter_index == 2) {
        tft.setTextColor(But_color);
        tft.drawString("0.8k", But_x, But_y + 4 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("3.6k", But_x, But_y + 4 * But_sp_y + 10);
        isFilterChanged = true;
        Filter_index = 0;
      }
    }
    if ((t_y >= (But_y + 4 * But_sp_y + 20) && t_y <= (But_y + 5 * But_sp_y + 15)) && (t_x >= 250 && t_x <= 319)) {
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(BC_DATUM);
      if (Menu_state == false) {
        tft.setTextColor(But_color);
        tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("Ron", But_x, But_y + 5 * But_sp_y + 10);
        Frit = F1;
        rit = true;
        Menu_state = true;
      } else {
        tft.setTextColor(But_color);
        tft.drawString("Ron", But_x, But_y + 5 * But_sp_y + 10);
        tft.setTextColor(But_text);
        tft.drawString("Rof", But_x, But_y + 5 * But_sp_y + 10);
        F1 = Frit;
        Fstr_compare(Fstring(F1), Fstring(Frit));
        set_Freq(0);
        rit = false;
        Menu_state = false;
      }
    }
    if ((t_y >= 130 && t_y <= 190) && (t_x >= 180 && t_x <= 240)) {
      Show_step(F1, Step_index, But_text);
      Step_state = true;
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(TFT_BLACK);
      snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);
      tft.drawString(buf, 150, 165);
      tft.setTextColor(But_active);
      Step_index = Step_index + 1;
      if (Step_index > 5) {
        Step_index = 0;
      }
      snprintf(buf, sizeof(buf), "Step %s", Step_txt[Step_index]);
      tft.drawString(buf, 150, 165);
      Show_step(F1, Step_index, But_active);
      tft.setFreeFont(SmallFont);
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(But_active);
    }
    if ((t_y >= 190) && (t_x <= 220)) {  //switching fft graph as bar or waterfall
      if (wf_bar == false) {
        tft.fillRect(19, 186, 224, 41, TFT_BLACK);  //cleaning graph space
        tft.pushImage(0, 183, 245, 55, fft_c02);    //fft frame as waterfall
        wf_bar = true;
      } else {
        tft.fillRect(19, 186, 224, 41, TFT_BLACK);  //cleaning graph space
        tft.pushImage(0, 183, 245, 55, fft_c01);    //fft frame as bar graph
        wf_bar = false;
      }
    }
    delay(250);
  }
}


//Si5351 generator frequency setting according to rotary encoder value
void set_Freq(int dir) {
  //if dir = 0 just set freq without changing
  if (dir == 1 or dir == -1) {
    F1 = F1 + dir * Step[Step_index];
  }
  if (F1 > 5000000000ULL) {  //resttriction for upper freq
    F1 = 5000000000ULL;
  }
  if (F1 < 330000000ULL) {  //restriction for lower freq -> don't change it, see si5351.h -> PLL_VCO_MIN = 400MHz
    F1 = 330000000ULL;
  }
  if (het_source == 0) {  //calculate si5351 when running direct from si5351
    pll_div = int(90000000000 / F1);
    if (pll_div & 1 == 1) {
      pll_div--;
    }
    if (pll_div > 126) {
      pll_div = 126;
    }
    pll_freq = F1 * pll_div;
    if (pll_div != pll_tmp) {
      si5351->output_enable(SI5351_CLK0, 0);
      si5351->output_enable(SI5351_CLK1, 0);

      // Ustawiamy najpierw docelową częstotliwość PLLA
      si5351->set_pll(pll_freq, SI5351_PLLA);

      // Bezpośrednia konfiguracja dzielników MultiSynth w trybie całkowitym (bez ułamków!)
      // W bibliotece Etherkit: p1 = 128 * divider - 512, p2 = 0, p3 = 1
      struct Si5351RegSet ms_reg;
      ms_reg.p1 = 128 * pll_div - 512;
      ms_reg.p2 = 0;
      ms_reg.p3 = 1;
      si5351->set_ms(SI5351_CLK0, ms_reg, 1, SI5351_OUTPUT_CLK_DIV_1, 0);
      si5351->set_ms(SI5351_CLK1, ms_reg, 1, SI5351_OUTPUT_CLK_DIV_1, 0);

      // Przypisanie źródła do PLLA i brak dodatkowego podziału R-div
      si5351->set_ms_source(SI5351_CLK0, SI5351_PLLA);
      si5351->set_ms_source(SI5351_CLK1, SI5351_PLLA);

      // Ustawienie przesunięcia fazy 90 stopni (wartość 'divider' w rejestrze PHOFF)
      si5351->set_phase(SI5351_CLK1, 0);
      si5351->set_phase(SI5351_CLK0, pll_div);

      // Włączenie wyjść i wykonanie jednego, czystego resetu PLLA na samym końcu
      si5351->output_enable(SI5351_CLK0, 1);
      si5351->output_enable(SI5351_CLK1, 1);
      delay(2);  // Krótka pauza na ustabilizowanie napięcia na wyjściach
      si5351->pll_reset(SI5351_PLLA);
      pll_tmp = pll_div;
    } else {
      si5351->set_pll(pll_freq, SI5351_PLLA);
    }
  } else {  //calculate si5351 division parameters when formatting by 7486+7474
    long long pll_lim;
    long long F11 = 2 * F1;  //si5351 have to operate on doubled working frequency
                             //if (F11 < 680000000ULL) {
                             //  pll_lim = 40000000000ULL;
                             //} else {
    pll_lim = 70000000000ULL;
    //}
    pll_div = int(pll_lim / F11);
    if (pll_div & 1 == 1) {
      pll_div++;
    }
    pll_tmp = pll_div * F11;
    si5351->set_freq_manual(F11, pll_tmp, SI5351_CLK0);
  }
}


//drawing touchscreen keys
void drawKeypad() {
  CwSsb.initButton(&tft, But_x, But_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  CwSsb.drawButton();
  UpDn.initButton(&tft, But_x, But_y + But_sp_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  UpDn.drawButton();
  Rit.initButton(&tft, But_x, But_y + 2 * But_sp_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  Rit.drawButton();
  Opt1.initButton(&tft, But_x, But_y + 3 * But_sp_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  Opt1.drawButton();
  Opt2.initButton(&tft, But_x, But_y + 4 * But_sp_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  Opt2.drawButton();
  Opt3.initButton(&tft, But_x, But_y + 5 * But_sp_y, 60, 30, TFT_WHITE, But_color, But_text, "", 1);  //&tft, x, y, w, h, outline, fill, text
  Opt3.drawButton();
}


//------------------------------------------TFT calibration screen------------------------------------------------
void touch_calibrate() {
  uint16_t calData[5];
  uint8_t calDataOK = 0;
  // check file system exists
  if (!SPIFFS.begin()) {
    Serial.println("formatting file system");
    SPIFFS.format();
    SPIFFS.begin();
  }
  // check if calibration file exists and size is correct
  if (SPIFFS.exists(CALIBRATION_FILE)) {
    if (REPEAT_CAL) {
      // Delete if we want to re-calibrate
      SPIFFS.remove(CALIBRATION_FILE);
    } else {
      File f = SPIFFS.open(CALIBRATION_FILE, "r");
      if (f) {
        if (f.readBytes((char *)calData, 14) == 14)
          calDataOK = 1;
        f.close();
      }
    }
  }
  if (calDataOK && !REPEAT_CAL) {
    // calibration data valid
    tft.setTouch(calData);
  } else {
    // data not valid so recalibrate
    tft.fillScreen(TFT_BLACK);
    tft.setCursor(20, 0);
    tft.setTextFont(2);
    tft.setTextSize(1);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.println("Touch corners as indicated");
    tft.setTextFont(1);
    tft.println();
    if (REPEAT_CAL) {
      tft.setTextColor(TFT_RED, TFT_BLACK);
      tft.println("Set REPEAT_CAL to false to stop this running again!");
    }
    tft.calibrateTouch(calData, TFT_MAGENTA, TFT_BLACK, 15);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.println("Calibration complete!");
    // store data
    File f = SPIFFS.open(CALIBRATION_FILE, "w");
    if (f) {
      f.write((const unsigned char *)calData, 14);
      f.close();
    }
  }
}

//Libraries
#include <MegaEncoderCounter.h>
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <LiquidCrystal.h>
#include <math.h>

//CPRs
#define CPR_1 2048 
#define CPR_2 2048 

//Sampling time
#define DLAY_uS 1000 
#define SAMPLING_TIME (DLAY_uS*1e-6)

//Gains
//1khz
#define K1  -0.010044956736259
#define K2  0.163428030973441       
#define K3  -0.004686519289387   
#define K4  0.010283563096741

//125 Hz
// #define K1  -0.008524705340770
// #define K2  0.144740710484346       
// #define K3  -0.004013947255341   
// #define K4  0.009055006648574

//200Hz
// #define K1 -0.010044956736259
// #define K2 0.163428030973441     
// #define K3 -0.004686519289387     
// #define K4 0.010283563096741

//Kt
#define Kt 0.033
#define Kt_inv 30.3

//DAC variables
#define a 1012.0 
#define b 2024.0 

//Filter Variables
#define wc 50.0
#define T SAMPLING_TIME

//Other Variables
#define M_PI 3.14159265358979323846 //π
#define ENGAGE_ZONE 0.35 //The angle the controller starts (20 degrees)
#define BUTTON_PIN 4 //Button
#define CURRENT_LIMIT 1.8

//Instantiation
MegaEncoderCounter megaEncoderCounter;
Adafruit_MCP4725 dac;
LiquidCrystal lcd(13, 8, 9, 10, 11, 12);

//Global Variables
float q1, q2; //θ , α
float q1_prev=0; //Previous q1 state
float q2_prev=0; //Previous q2 state
float dq1, dq2 ;  
float q2_dot=0;
float u; //Torque
float q1_dot_filt=0; //Filtered velocity q1
float q2_dot_filt=0; //Filtered velocity q2
float q1_dot_prev=0; //Previous velocity q1
float q2_dot_prev=0; //Previous velocity q2
float q1_offset=0;

unsigned long timer_cnt=0;

volatile byte wait=1; //Timer Wait

//Timer 0 used for delay(), millis(), micros()
//Timer 1 Compare Match (16bit)
ISR(TIMER1_COMPA_vect) 
{
  timer_cnt++;
  wait = 0;
}

void setCurrent(float Ides) 
{ 
  unsigned int toDAC;
  //Prevent current passing 1.8A
  if (Ides > CURRENT_LIMIT) 
  {
    Ides = CURRENT_LIMIT;
  }
  //Prevent current passing -1.8A
  else if (Ides < -CURRENT_LIMIT) 
  {
    Ides = -CURRENT_LIMIT;
  }
  //Calculate the value to send to DAC
  toDAC = (unsigned int)((a * Ides) + b);
  
  //Prevent value going over 4095 
  if (toDAC > 4095) 
  {
    toDAC = 4095;
  }
  //Send calculate value to DAC
  dac.setVoltage(toDAC, false);
}

//Calculate necessary Torque
void setTorque(float Tq) 
{ 
  setCurrent(Tq * Kt_inv); 
}

//Encoder 1 value to rads
float countsToAngle_X(long cnt) 
{
   return((cnt * 2 * PI) / CPR_1); 
}

//Encoder 2 value to rads
float countsToAngle_Y(long cnt) 
{  
  return((cnt * 2 * PI) / CPR_2);
}

//IIR filter
float iir_filter(float x_n, float x_n_prev, float y_n_prev)
{
  float y_n;
  y_n = (x_n * 2 * wc - x_n_prev * 2* wc - y_n_prev*(T * wc - 2))/(2+T*wc);
  return y_n;
}

float wrapToPi(float x) 
{
  if (x > M_PI)
  {
    x -= 2.0 * M_PI;
  }
  else if (x <= -M_PI) 
  {
    x += 2.0 * M_PI;
  }
  return x;
}

float switch_position()
{
  // Reset after 10000 cycles (10 seconds)
  if (timer_cnt > 10000) 
  {
    timer_cnt = 0; 
  }

  if (timer_cnt <= 5000) 
  {
    return 0.75; //Target 1
  }
  else 
  {
    return -0.75;  //Target 2
  }
}

void setup() 
{
  Serial.begin(1000000); //Baud Rate
  pinMode(BUTTON_PIN, INPUT_PULLUP); //Setup button
  dac.begin(0x60); //DAC 
  setCurrent(0); //0 Amps
  megaEncoderCounter.switchCountMode(4);  //(x4) encode
  megaEncoderCounter.XAxisReset();  //Reset X axis
  megaEncoderCounter.YAxisReset(); //Reset Y axis

  //Disable interrupts 
  noInterrupts();
  //Setup Timer
  TCCR1A = 0x00;             
  TCCR1B = 0x0B; //Prescaler 64 -> 250 ticks & CTC mode
  TIMSK1 = 0x02; //Enable timer 1 compare match OCR1A
  OCR1A = DLAY_uS/4 -1; 
  //Enable interrupts again     
  interrupts();
}

void loop()
{
//Reset Button
  if (digitalRead(BUTTON_PIN) == LOW) 
  { 
    megaEncoderCounter.XAxisReset();
    megaEncoderCounter.YAxisReset();
    u = 0;
  }

  //Get q1 & q2 values from encoders
  q1 = countsToAngle_X(megaEncoderCounter.XAxisGetCount()); 
  q2 = -countsToAngle_Y(megaEncoderCounter.YAxisGetCount());
  
  //Get q1 desired
  q1_offset = switch_position();
  q2 = q2 - M_PI;
  q1 = wrapToPi(q1);
  q2 = wrapToPi(q2);

  //Filtered velocity
  q1_dot_filt = iir_filter(q1, q1_prev, q1_dot_prev);
  q2_dot_filt = iir_filter(q2, q2_prev, q2_dot_prev);

  //Save current variables as previous for next iteration
  q1_prev = q1; 
  q2_prev = q2;
  q1_dot_prev = q1_dot_filt;
  q2_dot_prev = q2_dot_filt;

  float sign_v = 0.0;
  if (q1_dot_filt > 0) 
  {
    sign_v = 1.0;
  }
  else if (q1_dot_filt < 0) 
  {
    sign_v = -1.0;
  }

  //Control 
  u = -((q1 - q1_offset)*K1 + q2*K2 + q1_dot_filt*K3 + q2_dot_filt*K4) - 0.0000550*sign_v;

  //Declare when control starts working inside +-20 degrees
  if (abs(q2) < ENGAGE_ZONE) 
  {
      setTorque(u); 
  } 
  else 
  {
      setTorque(0);
  }  

  Serial.println(String(u) + "\t" + String(q1) + "\t" + String(q2) + "\t" + String(q1_dot_filt) + "\t" + String(q2_dot_filt));
  //Timer Interrupt
  while(wait);
  //Reset wait
  wait = 1;
}
